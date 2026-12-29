/************************************************************************************
* @file     : motorctrl.c
* @brief    : Motor control core.
* @details  : The ADC JEOS handler (20 kHz, priority 0) runs one beat per PWM period:
*             read and convert -> rotor angle, id and iq -> protect and step the state
*             machine -> statistics -> scope -> timing. Ownership:
*             - JEOS alone changes the state, MOE, CCR1-3 and the fault record.
*             - The main loop posts at most one request; JEOS consumes it on the next
*               beat, also when it rejects it or trips. A request's arguments
*               are written before the request, in the same masked section.
*             - JEOS reports back through sequence counters; only the main loop
*               advances the matching "seen" copies.
*             - The main loop publishes ADC offsets with IRQs masked.
*             - JEOS owns the ALIGN window and its result. The electrical zero in
*               use is a constant; ALIGN only checks it.
*             - JEOS owns the speed loop and its own speed estimate, both run once
*               per new angle. The main loop writes only the target speed.
* @author   : Stellan
* @date     : 2026-12-16
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "motorctrl.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include "stm32g4xx.h"

#include "as5600.h"
#include "bspcordic.h"
#include "bsppwm.h"
#include "bsptick.h"
#include "focpos.h"
#include "focspeed.h"
#include "log.h"
#include "motorprotect.h"
#include "motorscope.h"
#include "motorstats.h"
#include "motortiming.h"
#include "rotorspeed.h"
#include "scope.h"
#include "sensortask.h"

static const char *const gMotorCtrlTag = "motorctrl";

/* State machine: JEOS writes; the main loop reads and posts requests. */
static volatile eMotorCtrlState gMotorCtrlState = eMOTORCTRL_IDLE;
static volatile eMotorCtrlRequest gMotorCtrlRequest = eMOTORCTRL_REQUEST_NONE;
static eMotorCtrlRequest gMotorCtrlStartup;     /* JEOS only: the startup request taken in IDLE */
static volatile float gMotorCtrlHoldThetaRequest; /* Main writes before posting HOLD */
static float gMotorCtrlHoldTheta;               /* JEOS only: angle copied when HOLD is taken */
static volatile float gMotorCtrlHoldUdRequest;  /* Main writes before posting HOLD */
static float gMotorCtrlHoldUd;                  /* JEOS only: copied with HOLD, or the first STEP voltage */
static volatile float gMotorCtrlStepUdRequest;  /* Main writes before posting VOLTAGE_STEP */
static float gMotorCtrlStepUd;                  /* JEOS only: second STEP voltage */
static volatile stMotorCtrlCurrentStep gMotorCtrlCurrentRequest;   /* Main writes before posting a current-loop request */
static stMotorCtrlCurrentStep gMotorCtrlCurrentStep;    /* JEOS only: copied when one of them is taken */
static stFocPiDq gMotorCtrlPi;                  /* JEOS only: cleared at every RUN entry */
static volatile bool gMotorCtrlFeedForwardOn = true;    /* Main writes in IDLE with no request pending, JEOS reads */
static volatile bool gMotorCtrlAngleLeadOn = true;      /* Same access rule */
static uint32_t gMotorCtrlHoldTicks;            /* JEOS only: completed writes; I/F stops counting when the ramp starts */
static uint32_t gMotorCtrlChargeTicks;          /* JEOS only */
static uint32_t gMotorCtrlPrepMs;               /* JEOS only: when the startup request was taken */
static float gMotorCtrlFrameTheta;              /* JEOS only: d axis of the coming sample in the command-angle modes */
static uint32_t gMotorCtrlLostTicks;            /* JEOS only: beats in a row with the I/F rotor out of step */
static eMotorCtrlRequest gMotorCtrlPosted = eMOTORCTRL_REQUEST_NONE;    /* Main only: last accepted startup request */

/* Speed loop, mechanical rad/s, positive when a positive iq accelerates the rotor. */
_Static_assert(SENSORTASK_PERIOD_MS == 1U, "MOTORCTRL_SPEED_PERIOD_S is one angle read");
static volatile float gMotorCtrlSpeedTarget;        /* Single aligned word, main writes at any time, JEOS reads */
static volatile float gMotorCtrlSpeedKpRequest;     /* Main writes in IDLE before posting SPEED */
static volatile float gMotorCtrlSpeedKiTsRequest;   /* Same access rule */
static volatile float gMotorCtrlSpeedIqMaxRequest;  /* Same access rule: A */
static volatile float gMotorCtrlSpeedMaxStepRequest;    /* Same access rule: rad/s per angle read */
static stFocSpeed gMotorCtrlSpeed;                  /* JEOS only, accelGain set in motorCtrlInit() */
static stRotorSpeed gMotorCtrlRotorSpeed;           /* JEOS only: the sensor task has its own */
static uint32_t gMotorCtrlSpeedSequence;            /* JEOS only: last AS5600 sequence consumed */
static volatile float gMotorCtrlSpeedMeas;          /* JEOS writes, main prints */
static volatile float gMotorCtrlSpeedCommand;       /* JEOS writes, main prints: output of the ramp */
static volatile float gMotorCtrlSpeedIqRef;         /* JEOS writes, main prints: A, kept until the next angle */

/* Position loop, mechanical rad from the angle where RUN started, signs like the speed loop. */
static volatile float gMotorCtrlPosTarget;          /* Single aligned word, main writes at any time, JEOS reads */
static stFocPos gMotorCtrlPos;                      /* JEOS only, limits and kPos set in motorCtrlInit() */
static int32_t gMotorCtrlPosZero;                   /* JEOS only: sensor counts at angle 0 */
static volatile float gMotorCtrlPosPlan;            /* JEOS writes, main prints */
static volatile float gMotorCtrlPosMeas;            /* JEOS writes, main prints */

/* With Fs beats/s, one turn is Fs^2 counts. A step of Fs counts/beat
   means 1 Hz, so adding 5 to the step each beat gives exactly 5 Hz/s. */
_Static_assert((BSPPWM_PERIOD_HZ % MOTORCTRL_MILLIHZ_PER_HZ) == 0U, "SPIN needs integer counts per mHz");
_Static_assert(2ULL * BSPPWM_PERIOD_HZ * BSPPWM_PERIOD_HZ <= INT32_MAX, "SPIN phase must fit int32_t");
static volatile int32_t gMotorCtrlSpinStepRequest;  /* Main publishes with SPIN */
static volatile float gMotorCtrlSpinSlopeRequest;  /* Main publishes with SPIN */
static float gMotorCtrlSpinSlope;                  /* JEOS snapshot, V per count/beat */
static int32_t gMotorCtrlSpinTargetStep;           /* JEOS snapshot, counts/beat */
static int32_t gMotorCtrlSpinStep;                 /* JEOS ramp, counts/beat */
static int32_t gMotorCtrlSpinPhase;                /* JEOS phase, counts */

/* ALIGN scratch belongs to JEOS. A new window starts after the zero-angle wait. */
_Static_assert((BSPPWM_PERIOD_HZ % MOTORCTRL_MS_PER_S) == 0U, "ALIGN needs integer beats per ms");
_Static_assert((MOTORCTRL_ALIGN_UD_MV > 0L) && (MOTORCTRL_ALIGN_UD_MV <= MOTORCTRL_HOLD_UD_MAX_MV),
               "ALIGN voltage outside the HOLD range");
static uint16_t gMotorCtrlAlignRaw[MOTORCTRL_ALIGN_WINDOW];
static uint32_t gMotorCtrlAlignNext;
static uint32_t gMotorCtrlAlignCount;
static uint32_t gMotorCtrlAlignSince;            /* DWT at the start of collection */
static uint16_t gMotorCtrlAlignStartRaw;         /* Angle at the end of the +90 degree hold */
static volatile int32_t gMotorCtrlAlignMove;     /* Counts moved since then, positive = with the vector */
static uint32_t gMotorCtrlAlignLast;             /* Last AS5600 sequence consumed */
static volatile float gMotorCtrlAlignZero;       /* Zero measured by the last good ALIGN, rad in [0, 2*pi) */
static volatile bool gMotorCtrlAlignValid;       /* At least one good ALIGN since boot */
static volatile float gMotorCtrlOmegaE;         /* Single aligned word, sensor task writes, JEOS reads */
static float gMotorCtrlSecondsPerCycle;
static uint32_t gMotorCtrlMaxAgeCycles;
static volatile int8_t gMotorCtrlAlignResult;
static volatile uint32_t gMotorCtrlAlignSeq;
static uint32_t gMotorCtrlSeenAlignSeq;          /* Main only */

/* Replies: JEOS fills the result, then increments its sequence. */
static volatile stMotorCtrlFault gMotorCtrlLastFault;
static volatile uint32_t gMotorCtrlTripSeq;
static volatile uint32_t gMotorCtrlHoldCaptureMisses;  /* JEOS counts, main logs */
static uint32_t gMotorCtrlSeenHoldCaptureMisses; /* Main only */
static volatile uint32_t gMotorCtrlPrepBlocked; /* Limits still violated when the preparation ran out */
static volatile uint32_t gMotorCtrlPrepSeq;
static uint32_t gMotorCtrlSeenPrepSeq;          /* Main only */
static volatile uint32_t gMotorCtrlClearBlocked;
static volatile uint32_t gMotorCtrlClearSeq;
static uint32_t gMotorCtrlSeenTripSeq;          /* Main only */
static uint32_t gMotorCtrlSeenClearSeq;         /* Main only */

/* Conversion: scales are set once before arming the ADC; the main loop
   publishes a complete offset with IRQs masked. */
static volatile float gMotorCtrlVoltsPerCount;
static volatile float gMotorCtrlAmpsPerCount;
static volatile stFocMathAbc gMotorCtrlOffset;  /* U/V/W means in raw counts */
static volatile bool gMotorCtrlOffsetValid = false;
static volatile bool gMotorCtrlOffsetPublished; /* For this CALIB; JEOS clears at entry */
static stMotorStatsResult gMotorCtrlCalib;      /* Main only: result behind the offset */
static volatile stMotorCtrlSample gMotorCtrlSample;     /* Latest beat, for the main loop */

/**
* @brief  : Switch state and run the entry action of the new state.
* @param  : next Target state.
* @return : None
* @note   : JEOS only. Every state but CHARGE and RUN enters with MOE off.
**/
static void motorCtrlEnter(eMotorCtrlState next) {
    switch (next) {
    case eMOTORCTRL_IDLE:
        bspPwmOutputDisable();
        motorStatsStop();
        break;
    case eMOTORCTRL_CALIB:
        /* Preload zero duty well before CHARGE enables MOE. Keep the previous
           offset active until the new one is published. */
        bspPwmOutputDisable();
        bspPwmSetDuty(0.0f, 0.0f, 0.0f);
        gMotorCtrlOffsetPublished = false;
        motorStatsStart();
        break;
    case eMOTORCTRL_CHARGE:
        gMotorCtrlChargeTicks = MOTORCTRL_CHARGE_TICKS;
        bspPwmOutputEnable();
        break;
    case eMOTORCTRL_RUN:
        (void)focPiDqReset(&gMotorCtrlPi);
        /* The next beat measures before it writes a vector: use the coming angle, not
           the one left by the last run. */
        gMotorCtrlFrameTheta = gMotorCtrlHoldTheta;
        gMotorCtrlHoldTicks = 0U;
        gMotorCtrlLostTicks = 0U;
        gMotorCtrlSpinStep = 0;
        gMotorCtrlSpinPhase = 0;
        break;
    case eMOTORCTRL_FAULT:
        bspPwmOutputDisable();      /* First: shut down before any bookkeeping */
        motorStatsStop();
        motorProtectReset();
        break;
    default:
        break;  /* Callers pass constants only. */
    }
    gMotorCtrlState = next;
}

/**
* @brief  : Shut down and record the first trip. Never overwrite it in FAULT.
* @param  : mask All qualified violations on this beat.
* @param  : sample The beat that tripped.
* @return : None
* @note   : JEOS only. The scope stores this beat right after the trigger.
**/
static void motorCtrlTrip(uint32_t mask, const stMotorCtrlSample *sample) {
    motorCtrlEnter(eMOTORCTRL_FAULT);
    gMotorCtrlLastFault.mask = mask;
    gMotorCtrlLastFault.sample = *sample;
    gMotorCtrlLastFault.captureResult = motorScopeTriggerNow();
    gMotorCtrlTripSeq++;
}

/**
* @brief  : Apply a d/q voltage at the requested electrical angle.
* @param  : sample Converted measurements and command channels for this beat.
* @param  : theta Electrical angle in rad.
* @param  : ud Voltage in V along that angle.
* @param  : uq Voltage in V, 90 electrical degrees ahead of it.
* @return : True after writing all three duties, false after a calculation trip.
* @note   : JEOS only. All modes use the measured bus voltage.
**/
static bool motorCtrlApplyVector(stMotorCtrlSample *sample, float theta, float ud, float uq) {
    stFocMathAlphaBeta lVoltage;
    stFocMathAbc lDuty;
    float lSin;
    float lCos;

    bspCordicSinCos(theta, &lSin, &lCos);
    if ((focMathInvParkSinCos(ud, uq, lSin, lCos, &lVoltage) != FOCMATH_OK) ||
        (focMathSvpwm(lVoltage.alpha, lVoltage.beta, sample->vbus, &lDuty) != FOCMATH_OK)) {
        motorCtrlTrip(MOTORCTRL_FAULT_FOC, sample);
        return false;
    }
    bspPwmSetDuty(lDuty.a, lDuty.b, lDuty.c);
    motorTimingRecordWrite(TIM1->CNT, TIM1->CR1 & TIM_CR1_DIR);
    gMotorCtrlFrameTheta = theta;
    sample->theta = theta;
    sample->ud = ud;
    sample->uq = uq;
    return true;
}

/**
* @brief  : Publish signed electrical speed from the mechanical speed estimate.
* @param  : None
* @return : None
* @note   : Main loop only. JEOS checks the latest completed read independently.
**/
void motorCtrlUpdateSpeed(void) {
    const float lScale = (float)(MOTORCTRL_ENCODER_DIR * MOTORCTRL_POLE_PAIRS) *
                         (MOTORCTRL_TWO_PI / MOTORCTRL_SECONDS_PER_MIN);
    stSensorMotion lMotion;

    sensorGetMotion(&lMotion);
    gMotorCtrlOmegaE = (lMotion.valid && ((bspTickGetCycles() - lMotion.cycles) <= gMotorCtrlMaxAgeCycles))
                      ? lMotion.rpm * lScale : 0.0f;
}

/**
* @brief  : Estimate rotor electrical angle at JEOS entry for this PWM period.
* @param  : sample Feedback fields to fill, independent of the open-loop command.
* @param  : now DWT cycles at interrupt entry.
* @return : None
* @note   : JEOS only. The read timestamp already includes bus time in the age.
**/
static void motorCtrlEstimateAngle(stMotorCtrlSample *sample, uint32_t now) {
    stAs5600Sample lAngle;
    uint32_t lAge;
    uint32_t lPhase;
    float lTheta;

    sample->thetaEValid = false;
    sample->thetaE = 0.0f;
    sample->omegaE = 0.0f;
    if (as5600GetSample(&lAngle) != AS5600_OK) {
        return;
    }
    lAge = now - lAngle.cycles;
    if (lAge > gMotorCtrlMaxAgeCycles) {
        return;
    }
    sample->omegaE = gMotorCtrlOmegaE;

    /* Reduce the signed electrical phase modulo one encoder turn before scaling. */
    lPhase = (uint32_t)(MOTORCTRL_ENCODER_DIR * MOTORCTRL_POLE_PAIRS * (int32_t)lAngle.raw) & AS5600_ANGLE_MASK;
    lTheta = (float)lPhase * (MOTORCTRL_TWO_PI / (float)AS5600_COUNTS_PER_REV) - MOTORCTRL_ELEC_ZERO_RAD
             + sample->omegaE * ((float)lAge * gMotorCtrlSecondsPerCycle + MOTORCTRL_FILTER_DELAY_S);

    /* Remove whole turns in constant time, including reverse rotation. */
    lTheta -= (float)(int32_t)(lTheta / MOTORCTRL_TWO_PI) * MOTORCTRL_TWO_PI;
    if (lTheta < 0.0f) {
        lTheta += MOTORCTRL_TWO_PI;
    }
    sample->thetaE = (lTheta < MOTORCTRL_TWO_PI) ? lTheta : 0.0f;
    sample->thetaEValid = true;
}

/**
* @brief  : Turn the three phase currents of this beat into id and iq.
* @param  : sample This beat, with currents and thetaE filled in.
* @return : None
* @note   : JEOS only, every beat, before the state machine, so a trip records them.
*           The angle belongs to the sampling instant. HOLD, STEP, the id step, I/F and
*           ALIGN use the command angle the previous beat left for this one. Every other
*           mode, the iq step included, uses the rotor angle and reports zero without a
*           valid one. The mode of the last startup request stays in effect in IDLE.
**/
static void motorCtrlMeasureDq(stMotorCtrlSample *sample) {
    const bool lCommandFrame = (gMotorCtrlStartup == eMOTORCTRL_REQUEST_HOLD) ||
                               (gMotorCtrlStartup == eMOTORCTRL_REQUEST_VOLTAGE_STEP) ||
                               (gMotorCtrlStartup == eMOTORCTRL_REQUEST_CURRENT_STEP) ||
                               (gMotorCtrlStartup == eMOTORCTRL_REQUEST_CURRENT_SPIN) ||
                               (gMotorCtrlStartup == eMOTORCTRL_REQUEST_ALIGN);
    stFocMathAlphaBeta lCurrent;
    float lSin;
    float lCos;

    sample->currentDq = (stFocMathDq){0.0f, 0.0f};
    if (!lCommandFrame && !sample->thetaEValid) {
        return;
    }
    bspCordicSinCos(lCommandFrame ? gMotorCtrlFrameTheta : sample->thetaE, &lSin, &lCos);
    /* Both can only fail on a NULL output. */
    (void)focMathClarke3(sample->current.a, sample->current.b, sample->current.c, &lCurrent);
    (void)focMathParkSinCos(lCurrent.alpha, lCurrent.beta, lSin, lCos, &sample->currentDq);
}

/**
* @brief  : Get a recent AS5600 sample without starting a bus transaction.
* @param  : angle Destination for the latest completed read.
* @return : False while offline or if updates have stalled.
* @note   : Main loop or JEOS. The DWT subtraction also works across a wrap.
**/
static bool motorCtrlAlignRead(stAs5600Sample *angle) {
    return (as5600GetSample(angle) == AS5600_OK) &&
           ((bspTickGetCycles() - angle->cycles) < gMotorCtrlMaxAgeCycles);
}

/**
* @brief  : Signed shortest way from one raw angle to another.
* @param  : to   Later 12-bit angle.
* @param  : from Earlier 12-bit angle.
* @return : Counts in [-2048, 2048), correct across 4095 to 0 below half a turn.
**/
static inline int32_t motorCtrlRawDelta(uint16_t to, uint16_t from) {
    const int32_t lDelta = (int32_t)(((uint32_t)to - (uint32_t)from) & AS5600_ANGLE_MASK);

    return (lDelta >= (int32_t)(AS5600_COUNTS_PER_REV / 2U)) ? (lDelta - (int32_t)AS5600_COUNTS_PER_REV) : lDelta;
}

/**
* @brief  : Slide the window by one new read; publish the measured zero once settled in the right place.
* @param  : raw Latest 12-bit mechanical angle.
* @return : MOTORCTRL_OK when published, MOTORCTRL_ALIGN_PENDING while not settled,
*           MOTORCTRL_ERR_ALIGN_MOVE if settled without following the vector.
* @note   : JEOS only. Unwrap around the newest sample before both range and mean.
*           A rejected window keeps its newest samples for the next attempt.
**/
static int8_t motorCtrlAlignPush(uint16_t raw) {
    const int32_t lTurn = (int32_t)(AS5600_COUNTS_PER_REV * MOTORCTRL_ALIGN_WINDOW);
    int32_t lMin = 0;
    int32_t lMax = 0;
    int32_t lSum = 0;
    int32_t lPhase;

    gMotorCtrlAlignRaw[gMotorCtrlAlignNext] = raw;
    gMotorCtrlAlignNext = (gMotorCtrlAlignNext + 1U) % MOTORCTRL_ALIGN_WINDOW;
    if (gMotorCtrlAlignCount < MOTORCTRL_ALIGN_WINDOW) {
        gMotorCtrlAlignCount++;
    }
    if (gMotorCtrlAlignCount < MOTORCTRL_ALIGN_WINDOW) {
        return MOTORCTRL_ALIGN_PENDING;
    }
    for (uint32_t lIndex = 0U; lIndex < MOTORCTRL_ALIGN_WINDOW; lIndex++) {
        const int32_t lDelta = motorCtrlRawDelta(gMotorCtrlAlignRaw[lIndex], raw);

        if (lDelta < lMin) {
            lMin = lDelta;
        }
        if (lDelta > lMax) {
            lMax = lDelta;
        }
        if ((lMax - lMin) > MOTORCTRL_ALIGN_SPAN) {
            return MOTORCTRL_ALIGN_PENDING;
        }
        lSum += (int32_t)raw + lDelta;
    }

    /* A still rotor alone proves nothing: it may be unplugged, blocked or turning the
       wrong way. The electrical angle must have dropped by a quarter turn. */
    gMotorCtrlAlignMove = -MOTORCTRL_ENCODER_DIR * motorCtrlRawDelta(raw, gMotorCtrlAlignStartRaw);
    if ((gMotorCtrlAlignMove < MOTORCTRL_ALIGN_MOVE_MIN) || (gMotorCtrlAlignMove > MOTORCTRL_ALIGN_MOVE_MAX)) {
        return MOTORCTRL_ERR_ALIGN_MOVE;
    }

    /* Keep fractions of a count: one turn in sum units is 4096 * window.
       Feedback convention: wrap(direction * polePairs * thetaM - elecOffset). */
    lPhase = (MOTORCTRL_ENCODER_DIR * MOTORCTRL_POLE_PAIRS * lSum) % lTurn;
    if (lPhase < 0) {
        lPhase += lTurn;
    }
    gMotorCtrlAlignZero = (float)lPhase * (MOTORCTRL_TWO_PI / (float)lTurn);
    gMotorCtrlAlignValid = true;
    return MOTORCTRL_OK;
}

/**
* @brief  : Turn off the output and queue the alignment result for the main loop.
* @param  : result MOTORCTRL_OK or the reason for aborting.
* @return : None
* @note   : JEOS only. Failed attempts leave the last measured zero unchanged.
**/
static void motorCtrlFinishAlign(int8_t result) {
    motorCtrlEnter(eMOTORCTRL_IDLE);
    gMotorCtrlAlignResult = result;
    gMotorCtrlAlignSeq++;
}

/**
* @brief  : Pre-align at +90 electrical degrees, then hold zero until settled.
* @param  : sample This JEOS beat, including measured VBUS.
* @return : None
* @note   : JEOS only. Count the PWM writes across both phases. Gate the window by
*           read time as well as sequence so an in-flight old read cannot enter it.
**/
MOTORCTRL_FLASH_CODE static void motorCtrlAlign(stMotorCtrlSample *sample) {
    const uint32_t lTicksPerMs = BSPPWM_PERIOD_HZ / MOTORCTRL_MS_PER_S;
    const uint32_t lPreTicks = MOTORCTRL_ALIGN_PRE_MS * lTicksPerMs;
    const uint32_t lWaitTicks = lPreTicks + MOTORCTRL_ALIGN_SETTLE_MS * lTicksPerMs;
    const float lTheta = (gMotorCtrlHoldTicks < lPreTicks) ? (MOTORCTRL_TWO_PI * 0.25f) : 0.0f;
    const float lUd = (float)MOTORCTRL_ALIGN_UD_MV / (float)MOTORCTRL_MV_PER_V;
    stAs5600Sample lAngle;

    if (gMotorCtrlHoldTicks >= MOTORCTRL_ALIGN_TIMEOUT_MS * lTicksPerMs) {
        motorCtrlFinishAlign(MOTORCTRL_ERR_ALIGN_TIMEOUT);
        return;
    }
    if (!motorCtrlAlignRead(&lAngle)) {
        motorCtrlFinishAlign(MOTORCTRL_ERR_ENCODER);
        return;
    }
    if (gMotorCtrlHoldTicks == lPreTicks) {
        gMotorCtrlAlignStartRaw = lAngle.raw;   /* Still at +90: the zero vector loads after this beat */
    }
    if (gMotorCtrlHoldTicks == lWaitTicks) {
        gMotorCtrlAlignSince = bspTickGetCycles();
        gMotorCtrlAlignLast = lAngle.sequence;
        gMotorCtrlAlignCount = 0U;
        gMotorCtrlAlignNext = 0U;
    } else if ((gMotorCtrlHoldTicks > lWaitTicks) && (lAngle.sequence != gMotorCtrlAlignLast)) {
        if ((lAngle.sequence - gMotorCtrlAlignLast) != 1U) {
            gMotorCtrlAlignCount = 0U;
        }
        gMotorCtrlAlignLast = lAngle.sequence;
        if ((lAngle.cycles - gMotorCtrlAlignSince) <= (uint32_t)INT32_MAX) {
            const int8_t lResult = motorCtrlAlignPush(lAngle.raw);

            if (lResult != MOTORCTRL_ALIGN_PENDING) {
                motorCtrlFinishAlign(lResult);
                return;
            }
        }
    }
    if (motorCtrlApplyVector(sample, lTheta, lUd, MOTORCTRL_OPEN_LOOP_UQ_V)) {
        gMotorCtrlHoldTicks++;
    }
}

/**
* @brief  : Output the hold voltage vector for one beat, then stop after the hold time.
* @param  : sample This beat; theta and ud are filled in for the scope.
* @return : None
* @note   : JEOS only, in RUN. The first write triggers the capture, so its own
*           sample (taken before that duty reaches the valley) is the first after
*           the trigger. A failed voltage calculation trips with MOTORCTRL_FAULT_FOC.
**/
MOTORCTRL_FLASH_CODE static void motorCtrlHold(stMotorCtrlSample *sample) {
    /* Stop one full PWM period after the last commanded beat. */
    if (gMotorCtrlHoldTicks >= (MOTORCTRL_HOLD_SECONDS * BSPPWM_PERIOD_HZ)) {
        motorCtrlEnter(eMOTORCTRL_IDLE);
        return;
    }
    if (!motorCtrlApplyVector(sample, gMotorCtrlHoldTheta, gMotorCtrlHoldUd, MOTORCTRL_OPEN_LOOP_UQ_V)) {
        return;
    }
    if ((gMotorCtrlHoldTicks == 0U) && (motorScopeTriggerNow() != SCOPE_OK)) {
        /* Never move the trigger to a later beat if the capture was busy. */
        gMotorCtrlHoldCaptureMisses++;
    }
    gMotorCtrlHoldTicks++;
}

/**
* @brief  : Output the first voltage, then the second, along theta = 0, then stop.
* @param  : sample This beat; theta and ud are filled in for the scope.
* @return : None
* @note   : JEOS only, in RUN. The first write of the second voltage triggers the
*           capture, so as in HOLD the sample at t = 0 precedes the new voltage.
**/
MOTORCTRL_FLASH_CODE static void motorCtrlVoltageStep(stMotorCtrlSample *sample) {
    const bool lSecond = gMotorCtrlHoldTicks >= MOTORCTRL_STEP_TICKS;

    if (gMotorCtrlHoldTicks >= (2U * MOTORCTRL_STEP_TICKS)) {
        motorCtrlEnter(eMOTORCTRL_IDLE);
        return;
    }
    if (!motorCtrlApplyVector(sample, gMotorCtrlHoldTheta, lSecond ? gMotorCtrlStepUd : gMotorCtrlHoldUd,
                              MOTORCTRL_OPEN_LOOP_UQ_V)) {
        return;
    }
    if ((gMotorCtrlHoldTicks == MOTORCTRL_STEP_TICKS) && (motorScopeTriggerNow() != SCOPE_OK)) {
        gMotorCtrlHoldCaptureMisses++;
    }
    gMotorCtrlHoldTicks++;
}

/**
* @brief  : Run both current axes for one beat and write the resulting vector.
* @param  : sample This beat, with currentDq measured at theta.
* @param  : theta Angle of the d axis in rad.
* @param  : omegaE Speed of that axis in rad/s: rotor or commanded, 0 for a fixed angle.
* @param  : ref Current references in A.
* @return : True after writing the duties, false after a trip with MOTORCTRL_FAULT_FOC.
* @note   : JEOS only, in RUN. The feedforward takes the references: they carry no
*           measurement noise and close no second loop. The speed lags by 2 ms, the
*           integrators supply the rest. The voltage acts 50 us after the sample, so
*           its angle leads theta by the turn of the axis in that time, 1.8 degrees at
*           100 electrical Hz. The currents stay at theta.
**/
static bool motorCtrlRegulate(stMotorCtrlSample *sample, float theta, float omegaE, const stFocMathDq *ref) {
    stFocMathDq lFeedForward = {0.0f, 0.0f};
    stFocMathDq lVoltage;
    float lVoltageTheta = theta;

    if (gMotorCtrlFeedForwardOn &&
        (focPiDqFeedForward(omegaE, ref, MOTORCTRL_MOTOR_LS_H, MOTORCTRL_MOTOR_FLUX_WB, &lFeedForward) != FOCPI_OK)) {
        motorCtrlTrip(MOTORCTRL_FAULT_FOC, sample);
        return false;
    }
    if (focPiDqStep(&gMotorCtrlPi, ref, &sample->currentDq, &lFeedForward, gMotorCtrlCurrentStep.limitV, &lVoltage) != FOCPI_OK) {
        motorCtrlTrip(MOTORCTRL_FAULT_FOC, sample);
        return false;
    }
    if (gMotorCtrlAngleLeadOn &&
        (focMathLeadAngle(theta, omegaE, MOTORCTRL_VOLTAGE_DELAY_S, &lVoltageTheta) != FOCMATH_OK)) {
        motorCtrlTrip(MOTORCTRL_FAULT_FOC, sample);
        return false;
    }
    return motorCtrlApplyVector(sample, lVoltageTheta, lVoltage.d, lVoltage.q);
}

/**
* @brief  : Regulate one current axis to the first, then the second reference, the other to zero.
* @param  : sample This beat, with currentDq measured at the angle used here.
* @return : None
* @note   : JEOS only, in RUN. CURRENT_STEP drives id at theta = 0 and makes no torque.
*           IQ_STEP drives iq at the rotor angle and makes torque: hold the rotor, a
*           released one ends in an overspeed trip. Without a valid angle it trips on
*           the same beat with MOTORCTRL_FAULT_ENCODER.
*           The first beat that uses the second reference triggers the capture: its
*           sample at t = 0 precedes the step, and the voltage computed from it loads
*           25 us later.
**/
static void motorCtrlCurrentStep(stMotorCtrlSample *sample) {
    const bool lSecond = gMotorCtrlHoldTicks >= MOTORCTRL_STEP_TICKS;
    const bool lIqStep = (gMotorCtrlStartup == eMOTORCTRL_REQUEST_IQ_STEP);
    const float lAmp = lSecond ? gMotorCtrlCurrentStep.toA : gMotorCtrlCurrentStep.fromA;
    const stFocMathDq lRef = {lIqStep ? 0.0f : lAmp, lIqStep ? lAmp : 0.0f};
    const float lIntegral = gMotorCtrlPi.d.integral;

    if (gMotorCtrlHoldTicks >= (2U * MOTORCTRL_STEP_TICKS)) {
        motorCtrlEnter(eMOTORCTRL_IDLE);
        return;
    }
    if (lIqStep && !sample->thetaEValid) {
        motorCtrlTrip(MOTORCTRL_FAULT_ENCODER, sample);
        return;
    }
    if (!motorCtrlRegulate(sample, lIqStep ? sample->thetaE : gMotorCtrlHoldTheta, lIqStep ? sample->omegaE : 0.0f, &lRef)) {
        return;
    }
    if (gMotorCtrlCurrentStep.noAntiWindup) {
        /* Put back what focPiStep() held: a plain integrator that never stops. */
        gMotorCtrlPi.d.integral = lIntegral + (gMotorCtrlPi.d.kiTs * (lRef.d - sample->currentDq.d));
    }
    if ((gMotorCtrlHoldTicks == MOTORCTRL_STEP_TICKS) && (motorScopeTriggerNow() != SCOPE_OK)) {
        gMotorCtrlHoldCaptureMisses++;
    }
    gMotorCtrlHoldTicks++;
}

/**
* @brief  : Keep iq constant at the rotor angle, id at zero, for at most MOTORCTRL_TORQUE_SECONDS.
* @param  : sample This beat, with currentDq measured at the rotor angle.
* @return : None
* @note   : JEOS only, in RUN. A free rotor accelerates until the overspeed trip, which
*           motorCtrlStep() checks before this runs. Without a valid angle it trips on the
*           same beat with MOTORCTRL_FAULT_ENCODER: the speed reads zero then, so the
*           overspeed check would miss it. No capture here, so a trip finds the scope free.
**/
static void motorCtrlTorque(stMotorCtrlSample *sample) {
    const stFocMathDq lRef = {0.0f, gMotorCtrlCurrentStep.fromA};

    if (gMotorCtrlHoldTicks >= (MOTORCTRL_TORQUE_SECONDS * BSPPWM_PERIOD_HZ)) {
        motorCtrlEnter(eMOTORCTRL_IDLE);
        return;
    }
    if (!sample->thetaEValid) {
        motorCtrlTrip(MOTORCTRL_FAULT_ENCODER, sample);
        return;
    }
    if (motorCtrlRegulate(sample, sample->thetaE, sample->omegaE, &lRef)) {
        gMotorCtrlHoldTicks++;
    }
}

/**
* @brief  : Feed the speed estimate of the speed loop with a new angle.
* @param  : sample This beat, tells whether the latest angle is fresh.
* @return : True once per new angle, about every millisecond.
* @note   : JEOS only, in CALIB, CHARGE and RUN of SPEED and POSITION, so the window is full when the
*           loop starts. The sensor task gets the same angle up to 1 ms later. The encoder
*           direction is applied here and nowhere else in the speed loop.
**/
static bool motorCtrlMeasureSpeed(const stMotorCtrlSample *sample) {
    const float lScale = (float)MOTORCTRL_ENCODER_DIR * (MOTORCTRL_TWO_PI / MOTORCTRL_SECONDS_PER_MIN);
    stAs5600Sample lAngle;

    if (!sample->thetaEValid) {
        rotorSpeedReset(&gMotorCtrlRotorSpeed);     /* The rotor may turn unseen meanwhile */
        return false;
    }
    if ((as5600GetSample(&lAngle) != AS5600_OK) || (lAngle.sequence == gMotorCtrlSpeedSequence)) {
        return false;
    }
    gMotorCtrlSpeedSequence = lAngle.sequence;
    rotorSpeedUpdate(&gMotorCtrlRotorSpeed, lAngle.raw, lAngle.cycles);
    gMotorCtrlSpeedMeas = gMotorCtrlRotorSpeed.rpm * lScale;
    return true;
}

/**
* @brief  : Run the speed loop once.
* @param  : None
* @return : False if the speed loop rejected its input.
* @note   : JEOS only, in RUN, once per new angle. The first call takes the present speed as
*           the first command. That is far below the speed of a rotor that was coasting:
*           CHARGE has just braked it for 10 ms with all low sides on (300 to about 40 rpm
*           in simulation).
**/
static bool motorCtrlSpeedLoop(void) {
    float lIqRef;

    if (gMotorCtrlHoldTicks == 0U) {
        gMotorCtrlHoldTicks = 1U;
        if (focSpeedStart(&gMotorCtrlSpeed, gMotorCtrlSpeedMeas) != FOCSPEED_OK) {
            return false;
        }
    }
    if (focSpeedStep(&gMotorCtrlSpeed, gMotorCtrlSpeedTarget, gMotorCtrlSpeedMeas, &lIqRef) != FOCSPEED_OK) {
        return false;
    }
    gMotorCtrlSpeedCommand = gMotorCtrlSpeed.ramp.value;
    gMotorCtrlSpeedIqRef = lIqRef;
    return true;
}

/**
* @brief  : Run the position loop once.
* @param  : None
* @return : False if the position loop rejected its input.
* @note   : JEOS only, in RUN, once per new angle. The first angle of RUN becomes angle 0.
*           The angle counts turns: a step between two reads is taken the shortest way, so
*           it must stay below half a turn (30000 rpm at 1 kHz).
**/
MOTORCTRL_FLASH_CODE static bool motorCtrlPositionLoop(void) {
    const float lRadPerCount = (float)MOTORCTRL_ENCODER_DIR * (MOTORCTRL_TWO_PI / (float)ROTORSPEED_COUNTS_PER_REV);
    float lMeas;
    float lIqRef;

    if (gMotorCtrlHoldTicks == 0U) {
        gMotorCtrlHoldTicks = 1U;
        gMotorCtrlPosZero = rotorSpeedGetPosition(&gMotorCtrlRotorSpeed);
        if (focPosStart(&gMotorCtrlPos, 0.0f, gMotorCtrlSpeedMeas) != FOCPOS_OK) {
            return false;
        }
    }
    lMeas = (float)(rotorSpeedGetPosition(&gMotorCtrlRotorSpeed) - gMotorCtrlPosZero) * lRadPerCount;
    if (focPosStep(&gMotorCtrlPos, gMotorCtrlPosTarget, lMeas, gMotorCtrlSpeedMeas, &lIqRef) != FOCPOS_OK) {
        return false;
    }
    gMotorCtrlPosPlan = gMotorCtrlPos.planner.position;
    gMotorCtrlPosMeas = lMeas;
    gMotorCtrlSpeedCommand = gMotorCtrlPos.speed.ramp.value;
    gMotorCtrlSpeedIqRef = lIqRef;
    return true;
}

/**
* @brief  : Keep the rotor at the target speed or angle: current loop every beat, outer loops once per angle.
* @param  : sample This beat, with currentDq measured at the rotor angle.
* @return : None
* @note   : JEOS only, in RUN, until STOP or a trip. The current loop comes first: its duties
*           must be written before the valley, 25 us after the peak, and the outer loops take
*           too long for that. Their iq reference is used from the next beat on, 50 us later;
*           it is 0 until the first angle of RUN, 1 ms at most. Without a valid angle this
*           trips on the same beat with MOTORCTRL_FAULT_ENCODER, like TORQUE; that also covers
*           a stuck main loop, which starts the angle reads. STOP turns the outputs off and
*           the rotor coasts.
**/
static void motorCtrlSpeedRun(stMotorCtrlSample *sample) {
    stFocMathDq lRef = {0.0f, 0.0f};
    bool lOk;

    if (!sample->thetaEValid) {
        motorCtrlTrip(MOTORCTRL_FAULT_ENCODER, sample);
        return;
    }
    if (gMotorCtrlHoldTicks == 0U) {
        gMotorCtrlSpeedIqRef = 0.0f;        /* Not the one left by the last run */
    }
    lRef.q = gMotorCtrlSpeedIqRef;
    if (!motorCtrlRegulate(sample, sample->thetaE, sample->omegaE, &lRef)) {
        return;                             /* Tripped */
    }
    if (!motorCtrlMeasureSpeed(sample)) {
        return;                             /* No new angle */
    }
    lOk = (gMotorCtrlStartup == eMOTORCTRL_REQUEST_POSITION) ? motorCtrlPositionLoop() : motorCtrlSpeedLoop();
    if (!lOk) {
        motorCtrlTrip(MOTORCTRL_FAULT_FOC, sample);
    }
}

/**
* @brief  : Move the commanded frequency towards its target and the commanded angle by one beat.
* @param  : None
* @return : New electrical angle in rad, in [0, 2 pi).
* @note   : JEOS only. The target is less than half a turn per beat, so one correction
*           wraps either direction. Only the final angle uses float.
**/
static float motorCtrlSpinAdvance(void) {
    const int32_t lTurn = (int32_t)(BSPPWM_PERIOD_HZ * BSPPWM_PERIOD_HZ);
    const int32_t lDelta = gMotorCtrlSpinTargetStep - gMotorCtrlSpinStep;
    float lTheta;

    if (lDelta > MOTORCTRL_SPIN_RAMP_HZ_S) {
        gMotorCtrlSpinStep += MOTORCTRL_SPIN_RAMP_HZ_S;
    } else if (lDelta < -MOTORCTRL_SPIN_RAMP_HZ_S) {
        gMotorCtrlSpinStep -= MOTORCTRL_SPIN_RAMP_HZ_S;
    } else {
        gMotorCtrlSpinStep = gMotorCtrlSpinTargetStep;
    }
    gMotorCtrlSpinPhase += gMotorCtrlSpinStep;
    if (gMotorCtrlSpinPhase >= lTurn) {
        gMotorCtrlSpinPhase -= lTurn;
    } else if (gMotorCtrlSpinPhase < 0) {
        gMotorCtrlSpinPhase += lTurn;
    }
    lTheta = (float)gMotorCtrlSpinPhase * (MOTORCTRL_TWO_PI / (float)lTurn);
    /* A phase just below one turn can round to 2*pi in single precision. */
    return (lTheta < MOTORCTRL_TWO_PI) ? lTheta : 0.0f;
}

/**
* @brief  : Ramp the open-loop voltage vector to the target frequency and keep it turning.
* @param  : sample This beat, including measured VBUS.
* @return : None
* @note   : JEOS only. V/F: the voltage follows the present frequency, not the target, and
*           its magnitude only; the sign of the step alone sets the direction.
**/
static void motorCtrlSpin(stMotorCtrlSample *sample) {
    const float lTheta = motorCtrlSpinAdvance();
    const float lUd = MOTORCTRL_OPEN_LOOP_UD_V +
                      (gMotorCtrlSpinSlope * (float)((gMotorCtrlSpinStep < 0) ? -gMotorCtrlSpinStep : gMotorCtrlSpinStep));

    (void)motorCtrlApplyVector(sample, lTheta, lUd, MOTORCTRL_OPEN_LOOP_UQ_V);
}

/**
* @brief  : I/F: keep a constant id at the commanded angle and turn that angle.
* @param  : sample This beat, with currentDq measured at the commanded angle.
* @return : None
* @note   : JEOS only, in RUN. Hold at +90 degrees, then at 0, then ramp: a rotor that
*           happens to rest opposite to one angle feels no torque there, the other one
*           moves it. The loop uses the commanded angle and speed only. The sensor just
*           watches: beyond 90 degrees the pull gets weaker, so a rotor that stays there
*           for MOTORCTRL_IF_LOST_TICKS trips with MOTORCTRL_FAULT_SYNC. Its record holds
*           the commanded angle in theta.
**/
static void motorCtrlCurrentSpin(stMotorCtrlSample *sample) {
    const uint32_t lTicksPerMs = BSPPWM_PERIOD_HZ / MOTORCTRL_MS_PER_S;
    const uint32_t lPreTicks = MOTORCTRL_IF_PRE_MS * lTicksPerMs;
    const uint32_t lRampTicks = lPreTicks + (MOTORCTRL_IF_SETTLE_MS * lTicksPerMs);
    const stFocMathDq lRef = {gMotorCtrlCurrentStep.fromA, 0.0f};
    const float lTheta = gMotorCtrlFrameTheta;
    const float lOmegaE = (float)gMotorCtrlSpinStep * (MOTORCTRL_TWO_PI / (float)BSPPWM_PERIOD_HZ);

    if (!sample->thetaEValid) {
        motorCtrlTrip(MOTORCTRL_FAULT_ENCODER, sample);
        return;
    }
    if (gMotorCtrlHoldTicks >= lRampTicks) {
        const float lLag = fabsf(lTheta - sample->thetaE);      /* Both in [0, 2 pi) */

        if ((lLag > MOTORCTRL_IF_LOST_RAD) && (lLag < (MOTORCTRL_TWO_PI - MOTORCTRL_IF_LOST_RAD))) {
            gMotorCtrlLostTicks++;
        } else {
            gMotorCtrlLostTicks = 0U;
        }
        if (gMotorCtrlLostTicks >= MOTORCTRL_IF_LOST_TICKS) {
            sample->theta = lTheta;
            motorCtrlTrip(MOTORCTRL_FAULT_SYNC, sample);
            return;
        }
    }
    if (!motorCtrlRegulate(sample, lTheta, lOmegaE, &lRef)) {
        return;
    }
    /* Command angle of the next sample, for motorCtrlMeasureDq() and the next beat. */
    if (gMotorCtrlHoldTicks < lRampTicks) {
        gMotorCtrlHoldTicks++;
    }
    if (gMotorCtrlHoldTicks >= lRampTicks) {
        gMotorCtrlFrameTheta = motorCtrlSpinAdvance();
    } else {
        gMotorCtrlFrameTheta = (gMotorCtrlHoldTicks < lPreTicks) ? gMotorCtrlHoldTheta : 0.0f;
    }
}

/**
* @brief  : Tell whether a STOP request applies.
* @param  : state State to test.
* @return : True for CALIB, CHARGE and RUN.
**/
static inline bool motorCtrlIsActive(eMotorCtrlState state) {
    return (state == eMOTORCTRL_CALIB) || (state == eMOTORCTRL_CHARGE) || (state == eMOTORCTRL_RUN);
}

/**
* @brief  : Advance the state machine by one beat with at most one request.
* @param  : sample This beat.
* @return : None
* @note   : JEOS only. Priority: trip > STOP > the current state's own rule.
*           A trip consumes any pending request and skips all CCR writes.
**/
static void motorCtrlStep(stMotorCtrlSample *sample) {
    const eMotorCtrlRequest lRequest = gMotorCtrlRequest;
    const uint32_t lLimits = motorProtectLimits(sample);
    const bool lOutputOn = (gMotorCtrlState == eMOTORCTRL_CHARGE) || (gMotorCtrlState == eMOTORCTRL_RUN);
    const uint32_t lTrip = (gMotorCtrlState == eMOTORCTRL_FAULT) ? 0U : motorProtectQualify(lLimits, lOutputOn);

    gMotorCtrlRequest = eMOTORCTRL_REQUEST_NONE;
    if (lTrip != 0U) {
        motorCtrlTrip(lTrip, sample);
        return;
    }
    if ((lRequest == eMOTORCTRL_REQUEST_STOP) && motorCtrlIsActive(gMotorCtrlState)) {
        motorCtrlEnter(eMOTORCTRL_IDLE);
        return;
    }

    /* A low bus or a coasting rotor would otherwise leave the request armed: the motor
       would start by itself whenever the limits clear. OFFSET never turns the outputs on. */
    if ((gMotorCtrlState == eMOTORCTRL_CALIB) && (gMotorCtrlStartup != eMOTORCTRL_REQUEST_OFFSET) &&
        ((uint32_t)(bspTickGetMs() - gMotorCtrlPrepMs) >= MOTORCTRL_PREP_TIMEOUT_MS)) {
        motorCtrlEnter(eMOTORCTRL_IDLE);
        gMotorCtrlPrepBlocked = lLimits;
        gMotorCtrlPrepSeq++;
        return;
    }
    if ((gMotorCtrlStartup == eMOTORCTRL_REQUEST_ALIGN) &&
        ((gMotorCtrlState == eMOTORCTRL_CALIB) || (gMotorCtrlState == eMOTORCTRL_CHARGE))) {
        stAs5600Sample lAngle;

        if (!motorCtrlAlignRead(&lAngle)) {
            motorCtrlFinishAlign(MOTORCTRL_ERR_ENCODER);
            return;
        }
    }
    if (((gMotorCtrlStartup == eMOTORCTRL_REQUEST_SPEED) || (gMotorCtrlStartup == eMOTORCTRL_REQUEST_POSITION)) &&
        ((gMotorCtrlState == eMOTORCTRL_CALIB) || (gMotorCtrlState == eMOTORCTRL_CHARGE))) {
        (void)motorCtrlMeasureSpeed(sample);        /* Fill the window before RUN needs it */
    }

    switch (gMotorCtrlState) {
    case eMOTORCTRL_IDLE:
        if ((lRequest == eMOTORCTRL_REQUEST_START) || (lRequest == eMOTORCTRL_REQUEST_HOLD) ||
            (lRequest == eMOTORCTRL_REQUEST_SPIN) || (lRequest == eMOTORCTRL_REQUEST_VOLTAGE_STEP) ||
            (lRequest == eMOTORCTRL_REQUEST_CURRENT_STEP) || (lRequest == eMOTORCTRL_REQUEST_IQ_STEP) ||
            (lRequest == eMOTORCTRL_REQUEST_TORQUE) || (lRequest == eMOTORCTRL_REQUEST_CURRENT_SPIN) ||
            (lRequest == eMOTORCTRL_REQUEST_SPEED) || (lRequest == eMOTORCTRL_REQUEST_POSITION) ||
            (lRequest == eMOTORCTRL_REQUEST_ALIGN) || (lRequest == eMOTORCTRL_REQUEST_OFFSET)) {
            gMotorCtrlStartup = lRequest;
            gMotorCtrlPrepMs = bspTickGetMs();
            if (lRequest == eMOTORCTRL_REQUEST_SPIN) {
                gMotorCtrlSpinTargetStep = gMotorCtrlSpinStepRequest;
                gMotorCtrlSpinSlope = gMotorCtrlSpinSlopeRequest;
            } else if ((lRequest == eMOTORCTRL_REQUEST_HOLD) || (lRequest == eMOTORCTRL_REQUEST_VOLTAGE_STEP)) {
                gMotorCtrlHoldTheta = gMotorCtrlHoldThetaRequest;
                gMotorCtrlHoldUd = gMotorCtrlHoldUdRequest;
                gMotorCtrlStepUd = gMotorCtrlStepUdRequest;
            } else if ((lRequest == eMOTORCTRL_REQUEST_CURRENT_STEP) || (lRequest == eMOTORCTRL_REQUEST_IQ_STEP) ||
                       (lRequest == eMOTORCTRL_REQUEST_TORQUE) || (lRequest == eMOTORCTRL_REQUEST_CURRENT_SPIN) ||
                       (lRequest == eMOTORCTRL_REQUEST_SPEED) || (lRequest == eMOTORCTRL_REQUEST_POSITION)) {
                gMotorCtrlHoldTheta = gMotorCtrlHoldThetaRequest;
                gMotorCtrlSpinTargetStep = gMotorCtrlSpinStepRequest;   /* CURRENT_SPIN only */
                gMotorCtrlCurrentStep = gMotorCtrlCurrentRequest;
                gMotorCtrlPi.d.kp = gMotorCtrlCurrentStep.kp;
                gMotorCtrlPi.d.kiTs = gMotorCtrlCurrentStep.kiTs;
                gMotorCtrlPi.q = gMotorCtrlPi.d;    /* RUN entry clears both integrators */
                if ((lRequest == eMOTORCTRL_REQUEST_SPEED) || (lRequest == eMOTORCTRL_REQUEST_POSITION)) {
                    stFocSpeed *const lSpeed = (lRequest == eMOTORCTRL_REQUEST_SPEED) ? &gMotorCtrlSpeed : &gMotorCtrlPos.speed;

                    lSpeed->pi.kp = gMotorCtrlSpeedKpRequest;
                    lSpeed->pi.kiTs = gMotorCtrlSpeedKiTsRequest;
                    lSpeed->iqMax = gMotorCtrlSpeedIqMaxRequest;
                    gMotorCtrlSpeed.ramp.maxStep = gMotorCtrlSpeedMaxStepRequest;   /* POSITION keeps its own */
                    rotorSpeedReset(&gMotorCtrlRotorSpeed);
                }
            }
            motorCtrlEnter(eMOTORCTRL_CALIB);
        }
        break;
    case eMOTORCTRL_CALIB:
        /* Need a sample with the new offset. Startup also needs every limit in range:
           UV and overspeed do not trip with MOE off, so a low bus or a rotor still
           coasting too fast waits here without MOE, MOTORCTRL_PREP_TIMEOUT_MS at most. */
        if (gMotorCtrlOffsetPublished && sample->currentValid &&
            ((gMotorCtrlStartup == eMOTORCTRL_REQUEST_OFFSET) || (lLimits == 0U))) {
            motorCtrlEnter((gMotorCtrlStartup == eMOTORCTRL_REQUEST_OFFSET) ? eMOTORCTRL_IDLE : eMOTORCTRL_CHARGE);
        }
        break;
    case eMOTORCTRL_CHARGE:
        /* The entry beat starts interval 1, so RUN begins 200 periods after MOE. */
        gMotorCtrlChargeTicks--;
        if (gMotorCtrlChargeTicks == 0U) {
            motorCtrlEnter(eMOTORCTRL_RUN);
        }
        break;
    case eMOTORCTRL_RUN:
        /* START writes nothing: CCR keeps the zero duty preloaded at CALIB entry
           (all low sides on, zero voltage) until STOP. */
        switch (gMotorCtrlStartup) {
        case eMOTORCTRL_REQUEST_START:
            break;
        case eMOTORCTRL_REQUEST_HOLD:
            motorCtrlHold(sample);
            break;
        case eMOTORCTRL_REQUEST_ALIGN:
            motorCtrlAlign(sample);
            break;
        case eMOTORCTRL_REQUEST_VOLTAGE_STEP:
            motorCtrlVoltageStep(sample);
            break;
        case eMOTORCTRL_REQUEST_CURRENT_STEP:   /* Fall through: one function, two axes */
        case eMOTORCTRL_REQUEST_IQ_STEP:
            motorCtrlCurrentStep(sample);
            break;
        case eMOTORCTRL_REQUEST_TORQUE:
            motorCtrlTorque(sample);
            break;
        case eMOTORCTRL_REQUEST_SPEED:          /* Fall through: one function, two outer loops */
        case eMOTORCTRL_REQUEST_POSITION:
            motorCtrlSpeedRun(sample);
            break;
        case eMOTORCTRL_REQUEST_SPIN:
            motorCtrlSpin(sample);
            break;
        case eMOTORCTRL_REQUEST_CURRENT_SPIN:
            motorCtrlCurrentSpin(sample);
            break;
        default:
            motorCtrlTrip(MOTORCTRL_FAULT_STATE, sample);
            break;
        }
        break;
    case eMOTORCTRL_FAULT:
        if (lRequest == eMOTORCTRL_REQUEST_CLEAR) {
            /* Judge this beat's instantaneous limits: one bad bus sample refuses. */
            gMotorCtrlClearBlocked = lLimits;
            if (lLimits == 0U) {
                motorCtrlEnter(eMOTORCTRL_IDLE);
            }
            gMotorCtrlClearSeq++;
        }
        break;
    default:
        motorCtrlTrip(MOTORCTRL_FAULT_STATE, sample);
        return;
    }
}

/**
* @brief  : One control beat: convert, protect, step, then the bookkeeping.
* @param  : None
* @return : None
* @note   : Called from ADC1_2_IRQHandler (priority 0) once per PWM period, after the
*           JEOS flag is cleared. PC6 is low while it runs (width = handler time on the
*           scope); the DWT span also covers the two timing reads, so it is a little
*           longer. Statistics run after the step and only in CALIB: the CALIB entry
*           beat is sample one, a stop or trip beat is not counted. No logging and
*           no blocking here.
**/
static void motorCtrlAdcHandler(void) {
    const uint32_t lStart = bspTickGetCycles();          /* First: start of the timed span */
    const uint32_t lTim1Cnt = TIM1->CNT;                 /* Distance from the peak */
    const uint32_t lTim1Down = TIM1->CR1 & TIM_CR1_DIR;  /* DIR = 1 while counting down */
    stMotorCtrlSample lSample;

    bspAdcDebugPinLow();
    /* Read and convert. Currents stay zero until the first offset is published. */
    bspAdcReadRaw(&lSample.raw);
    lSample.vbus = (float)lSample.raw.vbus * gMotorCtrlVoltsPerCount;
    lSample.currentValid = gMotorCtrlOffsetValid;
    if (lSample.currentValid) {
        const float lK = gMotorCtrlAmpsPerCount;

        /* Minus: positive phase current (into the motor) flows up through its
           low-side shunt during the zero vector, so the amplifier reads below
           the offset. See hardware.md 4.1. */
        lSample.current.a = -((float)lSample.raw.u - gMotorCtrlOffset.a) * lK;
        lSample.current.b = -((float)lSample.raw.v - gMotorCtrlOffset.b) * lK;
        lSample.current.c = -((float)lSample.raw.w - gMotorCtrlOffset.c) * lK;
    } else {
        lSample.current = (stFocMathAbc){0.0f, 0.0f, 0.0f};
    }

    lSample.theta = 0.0f;
    lSample.ud = 0.0f;
    lSample.uq = 0.0f;
    motorCtrlEstimateAngle(&lSample, lStart);
    motorCtrlMeasureDq(&lSample);
    motorCtrlStep(&lSample);
    gMotorCtrlSample = lSample;
    if (gMotorCtrlState == eMOTORCTRL_CALIB) {
        motorStatsAdd(&lSample.raw);
    }
    motorScopeSample(&lSample, lStart);
    bspAdcDebugPinHigh();
    motorTimingRecord(lStart, lTim1Cnt, lTim1Down);     /* Last: ends the timed span */
}

/**
* @brief  : Set up the conversion scales, the scope and the JEOS handler.
* @param  : None
* @return : None
* @note   : Main loop, after bspAdcInit() succeeds and before arming the ADC.
**/
void motorCtrlInit(void) {
    const float lVddaV = (float)bspAdcGetVddaMv() / MOTORCTRL_MV_PER_V;
    const float lRadPerSPerRpm = MOTORCTRL_TWO_PI / MOTORCTRL_SECONDS_PER_MIN;

    gMotorCtrlSecondsPerCycle = 1.0f / (float)SystemCoreClock;
    gMotorCtrlMaxAgeCycles = (SystemCoreClock / MOTORCTRL_US_PER_S) * MOTORCTRL_ENCODER_MAX_AGE_US;
    gMotorCtrlVoltsPerCount = lVddaV / MOTORCTRL_ADC_FULL_SCALE * MOTORCTRL_VBUS_DIVIDER;
    gMotorCtrlAmpsPerCount = lVddaV / MOTORCTRL_ADC_FULL_SCALE / (MOTORCTRL_SHUNT_OHM * MOTORCTRL_CURRENT_GAIN);
    gMotorCtrlSpeed.accelGain = MOTORCTRL_MOTOR_J_KGM2 / (MOTORCTRL_MOTOR_KT * MOTORCTRL_SPEED_PERIOD_S);
    (void)motorCtrlSetSpeedLimit(MOTORCTRL_SPEED_IQ_MA, MOTORCTRL_SPEED_RAMP_RPM_S);   /* Cannot fail in IDLE */
    gMotorCtrlPos.speed.accelGain = gMotorCtrlSpeed.accelGain;
    gMotorCtrlPos.speed.ramp.maxStep = (float)MOTORCTRL_POS_COMMAND_RPM_S * lRadPerSPerRpm * MOTORCTRL_SPEED_PERIOD_S;
    gMotorCtrlPos.planner.maxSpeed = (float)MOTORCTRL_POS_PLAN_RPM * lRadPerSPerRpm;
    gMotorCtrlPos.planner.maxStep = (float)MOTORCTRL_POS_PLAN_RPM_S * lRadPerSPerRpm * MOTORCTRL_SPEED_PERIOD_S;
    gMotorCtrlPos.planner.period = MOTORCTRL_SPEED_PERIOD_S;
    gMotorCtrlPos.kPos = MOTORCTRL_TWO_PI * (float)MOTORCTRL_POS_BW_HZ;
    gMotorCtrlPos.maxCommand = (float)MOTORCTRL_POS_COMMAND_MAX_RPM * lRadPerSPerRpm;
    rotorSpeedInit(&gMotorCtrlRotorSpeed, SystemCoreClock);
    bspCordicInit();
    motorScopeInit();
    bspAdcSetHandler(motorCtrlAdcHandler);
}

/**
* @brief  : Restart rolling history right after the uploader releases it.
* @param  : None
* @return : None
* @note   : Comm task, after scopeRun(). Leave the buffer idle while the ADC is off.
**/
void motorCtrlServiceCapture(void) {
    if (bspAdcIsRunning() != 0U) {
        motorScopeArm();
    }
}

/**
* @brief  : Arm JEOS for a new session and translate the ADC driver result.
* @param  : None
* @return : MOTORCTRL_OK or MOTORCTRL_ERR_ADC_START.
* @note   : Main only, with the ADC stopped. The first IRQ can precede the return.
**/
static int8_t motorCtrlStartAdc(void) {
    int8_t lAdcResult;

    motorProtectNewSession();
    lAdcResult = bspAdcStart();
    if (lAdcResult != BSPADC_OK) {
        /* Stage code, not pass-through: BSPADC and BSPPWM codes overlap (-1...),
           so the console could not tell them apart. The driver code is logged. */
        LOG_E(gMotorCtrlTag, "bspAdcStart failed (BSPADC %d)", lAdcResult);
        return MOTORCTRL_ERR_ADC_START;
    }
    return MOTORCTRL_OK;
}

/**
* @brief  : Start sampling with fresh voltage streaks and rolling history.
* @param  : None
* @return : MOTORCTRL_OK or MOTORCTRL_ERR_ADC_START.
**/
int8_t motorCtrlStartSampling(void) {
    if (bspAdcIsRunning() != 0U) {
        return MOTORCTRL_OK;
    }
    motorScopeArm();
    return motorCtrlStartAdc();
}

/**
* @brief  : Stop sampling, only from IDLE: JEOS must keep running in every other state.
* @param  : None
* @return : MOTORCTRL_OK, MOTORCTRL_ERR_STATE if sampling is required,
*           MOTORCTRL_ERR_FAULT if the last JEOS tripped during the stop,
*           MOTORCTRL_ERR_ADC_STOP if the ADC did not stop in time,
*           or MOTORCTRL_ERR_ADC_START if recovery sampling cannot resume.
**/
int8_t motorCtrlStopSampling(void) {
    int8_t lAdcResult;

    if ((gMotorCtrlRequest != eMOTORCTRL_REQUEST_NONE) || (gMotorCtrlState != eMOTORCTRL_IDLE)) {
        return MOTORCTRL_ERR_STATE;
    }
    /* bspAdcStop() polls the hardware stop bit (bounded by BSPADC_TIMEOUT_US).
       Do not hold PRIMASK across that wait. A final JEOS can trip after the IDLE
       check, so recheck before canceling capture and resume ADC for recovery. */
    lAdcResult = bspAdcStop();
    if (lAdcResult != BSPADC_OK) {
        /* Stage code for the console; the driver code goes to the log. */
        LOG_E(gMotorCtrlTag, "bspAdcStop failed (BSPADC %d)", lAdcResult);
        return MOTORCTRL_ERR_ADC_STOP;
    }
    if (gMotorCtrlState == eMOTORCTRL_FAULT) {
        const int8_t lRet = motorCtrlStartAdc();

        return (lRet == MOTORCTRL_OK) ? MOTORCTRL_ERR_FAULT : lRet;
    }
    gMotorCtrlSample.thetaEValid = false;
    gMotorCtrlSample.thetaE = 0.0f;
    gMotorCtrlSample.omegaE = 0.0f;
    motorScopeCancel();
    return MOTORCTRL_OK;
}

/**
* @brief  : Post a startup request from IDLE.
* @param  : request Startup operation.
* @param  : holdThetaRad Angle for HOLD in rad.
* @param  : holdUd Voltage for HOLD, or the first one for VOLTAGE_STEP, in V.
* @param  : stepUd Second voltage for VOLTAGE_STEP in V.
* @param  : spinStep Signed target phase increment for SPIN and CURRENT_SPIN.
* @param  : spinSlope V/F slope for SPIN in V per unit of phase increment.
* @param  : currentStep Arguments of a current-loop request, NULL for every other one.
* @return : MOTORCTRL_OK, MOTORCTRL_ERR_STATE or MOTORCTRL_ERR_ADC_START.
* @note   : Publish parameters and request together. A refused request cannot
*           change the angle, voltage or frequency of an accepted operation.
**/
static int8_t motorCtrlPostStartup(eMotorCtrlRequest request, float holdThetaRad, float holdUd, float stepUd, int32_t spinStep, float spinSlope, const stMotorCtrlCurrentStep *currentStep) {
    int8_t lRet = motorCtrlStartSampling();
    uint32_t lPrimask;

    if (lRet != MOTORCTRL_OK) {
        return lRet;
    }
    lPrimask = __get_PRIMASK();
    __disable_irq();
    if ((gMotorCtrlState == eMOTORCTRL_IDLE) && (gMotorCtrlRequest == eMOTORCTRL_REQUEST_NONE)) {
        gMotorCtrlHoldThetaRequest = holdThetaRad;
        gMotorCtrlHoldUdRequest = holdUd;
        gMotorCtrlStepUdRequest = stepUd;
        gMotorCtrlSpinStepRequest = spinStep;
        gMotorCtrlSpinSlopeRequest = spinSlope;
        if (currentStep != NULL) {
            gMotorCtrlCurrentRequest = *currentStep;
        }
        gMotorCtrlRequest = request;
        gMotorCtrlPosted = request;
    } else {
        lRet = MOTORCTRL_ERR_STATE;
    }
    __set_PRIMASK(lPrimask);
    return lRet;
}

/**
* @brief  : Post an offset-only or full startup request from IDLE.
* @param  : runAfterCalib True to proceed to CHARGE and RUN (zero duty until STOP).
* @return : MOTORCTRL_OK, MOTORCTRL_ERR_STATE or MOTORCTRL_ERR_ADC_START.
* @note   : Main loop only.
**/
int8_t motorCtrlRequestStart(bool runAfterCalib) {
    return motorCtrlPostStartup(runAfterCalib ? eMOTORCTRL_REQUEST_START : eMOTORCTRL_REQUEST_OFFSET, 0.0f, 0.0f, 0.0f, 0, 0.0f, NULL);
}

/**
* @brief  : Request manual alignment with a live encoder, starting from IDLE.
* @param  : None
* @return : MOTORCTRL_ERR_ENCODER or the startup request result.
* @note   : Main loop only. JEOS rechecks the sensor before enabling the bridge.
**/
int8_t motorCtrlRequestAlign(void) {
    stAs5600Sample lAngle;

    if (!motorCtrlAlignRead(&lAngle)) {
        return MOTORCTRL_ERR_ENCODER;
    }
    return motorCtrlPostStartup(eMOTORCTRL_REQUEST_ALIGN, 0.0f, 0.0f, 0.0f, 0, 0.0f, NULL);
}

/**
* @brief  : Post a hold request: CALIB, CHARGE, then the hold vector for the hold time.
* @param  : thetaRad Electrical angle of the voltage vector in rad.
* @param  : udMilliVolt Voltage in mV, 1 to MOTORCTRL_HOLD_UD_MAX_MV.
* @return : MOTORCTRL_ERR_VOLTAGE or the startup request result.
* @note   : Main loop only. Check the range before arming the ADC. RUN returns to IDLE by itself after MOTORCTRL_HOLD_SECONDS.
**/
int8_t motorCtrlRequestHold(float thetaRad, int32_t udMilliVolt) {
    if ((udMilliVolt <= 0L) || (udMilliVolt > MOTORCTRL_HOLD_UD_MAX_MV)) {
        return MOTORCTRL_ERR_VOLTAGE;
    }
    return motorCtrlPostStartup(eMOTORCTRL_REQUEST_HOLD, thetaRad, (float)udMilliVolt / (float)MOTORCTRL_MV_PER_V, 0.0f, 0, 0.0f, NULL);
}

/**
* @brief  : Post a rising d-axis voltage step at theta = 0, through CALIB and CHARGE.
* @param  : fromMilliVolt First voltage in mV, above 0.
* @param  : toMilliVolt Second voltage in mV, above the first, up to MOTORCTRL_HOLD_UD_MAX_MV.
* @return : MOTORCTRL_ERR_VOLTAGE or the startup request result.
* @note   : Main loop only. Each voltage lasts MOTORCTRL_STEP_TICKS, then RUN returns to
*           IDLE by itself. Align the rotor with a hold at 0 degrees first.
**/
int8_t motorCtrlRequestVoltageStep(int32_t fromMilliVolt, int32_t toMilliVolt) {
    if ((fromMilliVolt <= 0L) || (toMilliVolt <= fromMilliVolt) || (toMilliVolt > MOTORCTRL_HOLD_UD_MAX_MV)) {
        return MOTORCTRL_ERR_VOLTAGE;
    }
    return motorCtrlPostStartup(eMOTORCTRL_REQUEST_VOLTAGE_STEP, 0.0f, (float)fromMilliVolt / (float)MOTORCTRL_MV_PER_V,
                                (float)toMilliVolt / (float)MOTORCTRL_MV_PER_V, 0, 0.0f, NULL);
}

/**
* @brief  : Turn the bandwidth into gains and post a current-loop request.
* @param  : request CURRENT_STEP, IQ_STEP, TORQUE, CURRENT_SPIN, SPEED or POSITION.
* @param  : fromMilliAmp First reference in mA, already checked.
* @param  : toMilliAmp Second reference in mA, already checked.
* @param  : bandwidthHz Current loop bandwidth in Hz, sets both gains.
* @param  : holdThetaRad Angle of the first beat for the command-angle modes in rad.
* @param  : spinStep Signed target phase increment for CURRENT_SPIN.
* @param  : limitV Limit of the voltage vector length in V.
* @param  : noAntiWindup True only for the anti-windup test.
* @return : MOTORCTRL_ERR_BANDWIDTH or the startup request result.
* @note   : Main loop only.
**/
static int8_t motorCtrlPostCurrentStep(eMotorCtrlRequest request, int32_t fromMilliAmp, int32_t toMilliAmp, int32_t bandwidthHz,
                                       float holdThetaRad, int32_t spinStep, float limitV, bool noAntiWindup) {
    const float lOmegaC = MOTORCTRL_TWO_PI * (float)bandwidthHz;
    const stMotorCtrlCurrentStep lStep = {
        .fromA = (float)fromMilliAmp / (float)MOTORCTRL_MA_PER_A,
        .toA = (float)toMilliAmp / (float)MOTORCTRL_MA_PER_A,
        .kp = MOTORCTRL_MOTOR_LS_H * lOmegaC,
        .kiTs = MOTORCTRL_MOTOR_RS_OHM * lOmegaC / (float)BSPPWM_PERIOD_HZ,
        .limitV = limitV,
        .noAntiWindup = noAntiWindup,
    };

    if ((bandwidthHz < MOTORCTRL_CURRENT_BW_MIN_HZ) || (bandwidthHz > MOTORCTRL_CURRENT_BW_MAX_HZ)) {
        return MOTORCTRL_ERR_BANDWIDTH;
    }
    return motorCtrlPostStartup(request, holdThetaRad, 0.0f, 0.0f, spinStep, 0.0f, &lStep);
}

/**
* @brief  : Post a closed-loop d-axis current step at theta = 0, through CALIB and CHARGE.
* @param  : fromMilliAmp First reference in mA, 1 to MOTORCTRL_CURRENT_MAX_MA.
* @param  : toMilliAmp Second reference in mA, same range, above or below the first.
* @param  : bandwidthHz Current loop bandwidth in Hz, sets both gains.
* @return : MOTORCTRL_ERR_CURRENT, MOTORCTRL_ERR_BANDWIDTH or the startup request result.
* @note   : Main loop only. Each reference lasts MOTORCTRL_STEP_TICKS, then RUN returns to
*           IDLE by itself. A positive id holds the rotor at 0 degrees; a negative one
*           would turn it around. Align the rotor with a hold at 0 degrees first.
**/
int8_t motorCtrlRequestCurrentStep(int32_t fromMilliAmp, int32_t toMilliAmp, int32_t bandwidthHz) {
    if ((fromMilliAmp <= 0L) || (fromMilliAmp > MOTORCTRL_CURRENT_MAX_MA) ||
        (toMilliAmp <= 0L) || (toMilliAmp > MOTORCTRL_CURRENT_MAX_MA)) {
        return MOTORCTRL_ERR_CURRENT;
    }
    return motorCtrlPostCurrentStep(eMOTORCTRL_REQUEST_CURRENT_STEP, fromMilliAmp, toMilliAmp, bandwidthHz, 0.0f, 0,
                                    MOTORCTRL_CURRENT_LIMIT_V, false);
}

/**
* @brief  : Post the anti-windup test: an id step down from a reference the voltage cannot reach.
* @param  : antiWindup False to let the d integrator run on while the voltage is limited.
* @return : Startup request result.
* @note   : Main loop only. The same as motorCtrlRequestCurrentStep() with the fixed
*           MOTORCTRL_AW_TEST_* values. The voltage limit keeps the current below 215 mA in
*           both cases. The setting ends with the run: every other request has anti-windup.
**/
int8_t motorCtrlRequestAntiWindupTest(bool antiWindup) {
    return motorCtrlPostCurrentStep(eMOTORCTRL_REQUEST_CURRENT_STEP, MOTORCTRL_AW_TEST_FROM_MA, MOTORCTRL_AW_TEST_TO_MA,
                                    MOTORCTRL_CURRENT_BW_HZ, 0.0f, 0, MOTORCTRL_AW_TEST_LIMIT_V, !antiWindup);
}

/**
* @brief  : Post a closed-loop q-axis current step at the rotor angle, with id = 0.
* @param  : fromMilliAmp First reference in mA, within +-MOTORCTRL_IQ_MAX_MA.
* @param  : toMilliAmp Second reference in mA, same range. The sign sets the torque direction.
* @param  : bandwidthHz Current loop bandwidth in Hz, sets both gains.
* @return : MOTORCTRL_ERR_CURRENT, MOTORCTRL_ERR_ENCODER, MOTORCTRL_ERR_BANDWIDTH or the
*           startup request result.
* @note   : Main loop only. This makes torque, so hold the rotor: released at 300 mA it
*           reaches the overspeed trip in about 50 ms. JEOS checks the angle again on
*           every beat.
**/
int8_t motorCtrlRequestIqStep(int32_t fromMilliAmp, int32_t toMilliAmp, int32_t bandwidthHz) {
    stAs5600Sample lAngle;

    if ((fromMilliAmp < -MOTORCTRL_IQ_MAX_MA) || (fromMilliAmp > MOTORCTRL_IQ_MAX_MA) ||
        (toMilliAmp < -MOTORCTRL_IQ_MAX_MA) || (toMilliAmp > MOTORCTRL_IQ_MAX_MA)) {
        return MOTORCTRL_ERR_CURRENT;
    }
    if (!motorCtrlAlignRead(&lAngle)) {
        return MOTORCTRL_ERR_ENCODER;
    }
    return motorCtrlPostCurrentStep(eMOTORCTRL_REQUEST_IQ_STEP, fromMilliAmp, toMilliAmp, bandwidthHz, 0.0f, 0,
                                    MOTORCTRL_CURRENT_LIMIT_V, false);
}

/**
* @brief  : Post a constant iq at the rotor angle with id = 0, through CALIB and CHARGE.
* @param  : milliAmp Current in mA, within +-MOTORCTRL_TORQUE_MAX_MA. The sign sets the
*           torque direction; 0 lets the rotor turn freely with the loop closed.
* @param  : bandwidthHz Current loop bandwidth in Hz, sets both gains.
* @return : MOTORCTRL_ERR_CURRENT, MOTORCTRL_ERR_ENCODER, MOTORCTRL_ERR_BANDWIDTH or the
*           startup request result.
* @note   : Main loop only. Ends with STOP, any trip or after MOTORCTRL_TORQUE_SECONDS.
**/
int8_t motorCtrlRequestTorque(int32_t milliAmp, int32_t bandwidthHz) {
    stAs5600Sample lAngle;

    if ((milliAmp < -MOTORCTRL_TORQUE_MAX_MA) || (milliAmp > MOTORCTRL_TORQUE_MAX_MA)) {
        return MOTORCTRL_ERR_CURRENT;
    }
    if (!motorCtrlAlignRead(&lAngle)) {
        return MOTORCTRL_ERR_ENCODER;
    }
    return motorCtrlPostCurrentStep(eMOTORCTRL_REQUEST_TORQUE, milliAmp, milliAmp, bandwidthHz, 0.0f, 0,
                                    MOTORCTRL_CURRENT_LIMIT_V, false);
}

/**
* @brief  : Post an I/F rotation: constant current at a commanded angle, through CALIB and CHARGE.
* @param  : targetMilliHz Signed electrical frequency in mHz, within +-MOTORCTRL_IF_MAX_HZ, not 0.
* @param  : milliAmp Current in mA, MOTORCTRL_IF_CURRENT_MIN_MA to _MAX_MA.
* @return : MOTORCTRL_ERR_FREQUENCY, MOTORCTRL_ERR_CURRENT, MOTORCTRL_ERR_ENCODER or the
*           startup request result.
* @note   : Main loop only. Turns until STOP or a trip. The control needs no sensor; the
*           angle only tells whether the rotor follows, so a run without it is refused.
**/
int8_t motorCtrlRequestCurrentSpin(int32_t targetMilliHz, int32_t milliAmp) {
    const int32_t lLimit = MOTORCTRL_IF_MAX_HZ * (int32_t)MOTORCTRL_MILLIHZ_PER_HZ;
    const int32_t lCountsPerMilliHz = (int32_t)(BSPPWM_PERIOD_HZ / MOTORCTRL_MILLIHZ_PER_HZ);
    stAs5600Sample lAngle;

    if ((targetMilliHz == 0) || (targetMilliHz < -lLimit) || (targetMilliHz > lLimit)) {
        return MOTORCTRL_ERR_FREQUENCY;
    }
    if ((milliAmp < MOTORCTRL_IF_CURRENT_MIN_MA) || (milliAmp > MOTORCTRL_IF_CURRENT_MAX_MA)) {
        return MOTORCTRL_ERR_CURRENT;
    }
    if (!motorCtrlAlignRead(&lAngle)) {
        return MOTORCTRL_ERR_ENCODER;
    }
    return motorCtrlPostCurrentStep(eMOTORCTRL_REQUEST_CURRENT_SPIN, milliAmp, milliAmp, MOTORCTRL_CURRENT_BW_HZ,
                                    MOTORCTRL_TWO_PI * 0.25f, targetMilliHz * lCountsPerMilliHz, MOTORCTRL_CURRENT_LIMIT_V, false);
}

/**
* @brief  : Post a mode with a speed loop after setting the gains of that loop.
* @param  : request SPEED or POSITION, its target already written.
* @param  : bandwidthHz Speed loop bandwidth in Hz, already checked.
* @return : Startup request result.
* @note   : Main loop only, in IDLE with no request pending: JEOS reads the gains when it
*           takes the request.
**/
static int8_t motorCtrlPostSpeedLoop(eMotorCtrlRequest request, int32_t bandwidthHz) {
    const float lOmegaC = MOTORCTRL_TWO_PI * (float)bandwidthHz;
    const float lKp = MOTORCTRL_MOTOR_J_KGM2 * lOmegaC / MOTORCTRL_MOTOR_KT;

    gMotorCtrlSpeedKpRequest = lKp;
    gMotorCtrlSpeedKiTsRequest = lKp * (lOmegaC / MOTORCTRL_SPEED_KI_DIVIDER) * MOTORCTRL_SPEED_PERIOD_S;
    return motorCtrlPostCurrentStep(request, 0, 0, MOTORCTRL_CURRENT_BW_HZ, 0.0f, 0, MOTORCTRL_CURRENT_LIMIT_V, false);
}

/**
* @brief  : Start the speed loop through CALIB and CHARGE, or change the target of a running one.
* @param  : rpm Target speed in mechanical rpm, within +-MOTORCTRL_SPEED_MAX_RPM. Positive turns
*           the way a positive iq does; 0 regulates to standstill.
* @param  : bandwidthHz Speed loop bandwidth, MOTORCTRL_SPEED_BW_MIN_HZ to _MAX_HZ, or 0 for
*           MOTORCTRL_SPEED_BW_HZ. A running loop keeps its bandwidth and accepts only 0.
* @return : MOTORCTRL_ERR_SPEED, MOTORCTRL_ERR_BANDWIDTH, MOTORCTRL_ERR_ENCODER,
*           MOTORCTRL_ERR_STATE or the startup request result.
* @note   : Main loop only. Outside IDLE the last accepted startup request is the one JEOS
*           is running. JEOS reads neither the target nor the gains before it takes SPEED.
**/
int8_t motorCtrlRequestSpeed(int32_t rpm, int32_t bandwidthHz) {
    const float lTarget = (float)rpm * (MOTORCTRL_TWO_PI / MOTORCTRL_SECONDS_PER_MIN);
    stAs5600Sample lAngle;

    if ((rpm < -MOTORCTRL_SPEED_MAX_RPM) || (rpm > MOTORCTRL_SPEED_MAX_RPM)) {
        return MOTORCTRL_ERR_SPEED;
    }
    if ((bandwidthHz != 0) && ((bandwidthHz < MOTORCTRL_SPEED_BW_MIN_HZ) || (bandwidthHz > MOTORCTRL_SPEED_BW_MAX_HZ))) {
        return MOTORCTRL_ERR_BANDWIDTH;
    }
    if (motorCtrlIsActive(gMotorCtrlState) && (gMotorCtrlPosted == eMOTORCTRL_REQUEST_SPEED) && (bandwidthHz == 0)) {
        gMotorCtrlSpeedTarget = lTarget;
        return MOTORCTRL_OK;
    }
    if ((gMotorCtrlState != eMOTORCTRL_IDLE) || (gMotorCtrlRequest != eMOTORCTRL_REQUEST_NONE)) {
        return MOTORCTRL_ERR_STATE;
    }
    if (!motorCtrlAlignRead(&lAngle)) {
        return MOTORCTRL_ERR_ENCODER;
    }
    gMotorCtrlSpeedTarget = lTarget;
    return motorCtrlPostSpeedLoop(eMOTORCTRL_REQUEST_SPEED, (bandwidthHz == 0) ? MOTORCTRL_SPEED_BW_HZ : bandwidthHz);
}

/**
* @brief  : Start the position loop through CALIB and CHARGE, or change the target of a running one.
* @param  : degrees Target angle in whole mechanical degrees, within +-MOTORCTRL_POS_MAX_DEG,
*           from the angle where RUN started. Positive the way a positive iq turns the rotor.
* @return : MOTORCTRL_ERR_POSITION, MOTORCTRL_ERR_ENCODER, MOTORCTRL_ERR_STATE or the
*           startup request result.
* @note   : Main loop only, same rules as motorCtrlRequestSpeed(). A running loop keeps its
*           angle 0, a new start sets it again. The iq limit of motorCtrlSetSpeedLimit()
*           applies, its ramp does not.
**/
int8_t motorCtrlRequestPosition(int32_t degrees) {
    const float lTarget = (float)degrees * (MOTORCTRL_TWO_PI / MOTORCTRL_DEG_PER_TURN);
    stAs5600Sample lAngle;

    if ((degrees < -MOTORCTRL_POS_MAX_DEG) || (degrees > MOTORCTRL_POS_MAX_DEG)) {
        return MOTORCTRL_ERR_POSITION;
    }
    if (motorCtrlIsActive(gMotorCtrlState) && (gMotorCtrlPosted == eMOTORCTRL_REQUEST_POSITION)) {
        gMotorCtrlPosTarget = lTarget;
        return MOTORCTRL_OK;
    }
    if ((gMotorCtrlState != eMOTORCTRL_IDLE) || (gMotorCtrlRequest != eMOTORCTRL_REQUEST_NONE)) {
        return MOTORCTRL_ERR_STATE;
    }
    if (!motorCtrlAlignRead(&lAngle)) {
        return MOTORCTRL_ERR_ENCODER;
    }
    gMotorCtrlPosTarget = lTarget;
    return motorCtrlPostSpeedLoop(eMOTORCTRL_REQUEST_POSITION, MOTORCTRL_POS_SPEED_BW_HZ);
}

/**
* @brief  : Set the iq limit and the ramp of the next speed loop. The position loop takes only the limit.
* @param  : milliAmp Limit of the iq reference, MOTORCTRL_SPEED_IQ_MIN_MA to _MAX_MA.
* @param  : rampRpmPerS Ramp of the speed command for both directions,
*           MOTORCTRL_SPEED_RAMP_MIN_RPM_S to _MAX_RPM_S.
* @return : MOTORCTRL_OK, MOTORCTRL_ERR_CURRENT, MOTORCTRL_ERR_RAMP or MOTORCTRL_ERR_STATE.
* @note   : Main loop only, in IDLE like motorCtrlSetFeedForward(), so one run has one
*           setting. Kept until the next call or a reset.
**/
int8_t motorCtrlSetSpeedLimit(int32_t milliAmp, int32_t rampRpmPerS) {
    if ((milliAmp < MOTORCTRL_SPEED_IQ_MIN_MA) || (milliAmp > MOTORCTRL_SPEED_IQ_MAX_MA)) {
        return MOTORCTRL_ERR_CURRENT;
    }
    if ((rampRpmPerS < MOTORCTRL_SPEED_RAMP_MIN_RPM_S) || (rampRpmPerS > MOTORCTRL_SPEED_RAMP_MAX_RPM_S)) {
        return MOTORCTRL_ERR_RAMP;
    }
    if ((gMotorCtrlState != eMOTORCTRL_IDLE) || (gMotorCtrlRequest != eMOTORCTRL_REQUEST_NONE)) {
        return MOTORCTRL_ERR_STATE;
    }
    gMotorCtrlSpeedIqMaxRequest = (float)milliAmp / (float)MOTORCTRL_MA_PER_A;
    gMotorCtrlSpeedMaxStepRequest = (float)rampRpmPerS * (MOTORCTRL_TWO_PI / MOTORCTRL_SECONDS_PER_MIN) * MOTORCTRL_SPEED_PERIOD_S;
    return MOTORCTRL_OK;
}

/**
* @brief  : Turn the feedforward of the rotor-angle modes on or off, on after boot.
* @param  : enable True to add it to the PI outputs.
* @return : MOTORCTRL_OK or MOTORCTRL_ERR_STATE.
* @note   : Main loop only. Refused outside IDLE: the integrator already carries the
*           back-EMF, so switching while the rotor turns would add it twice for a moment.
*           JEOS leaves IDLE only on a request from this loop, so no masking is needed.
**/
int8_t motorCtrlSetFeedForward(bool enable) {
    if ((gMotorCtrlState != eMOTORCTRL_IDLE) || (gMotorCtrlRequest != eMOTORCTRL_REQUEST_NONE)) {
        return MOTORCTRL_ERR_STATE;
    }
    gMotorCtrlFeedForwardOn = enable;
    return MOTORCTRL_OK;
}

/**
* @brief  : Turn the angle lead of the current-loop voltage on or off, on after boot.
* @param  : enable True to write the voltage at the angle the rotor will have reached.
* @return : MOTORCTRL_OK or MOTORCTRL_ERR_STATE.
* @note   : Main loop only, in IDLE like motorCtrlSetFeedForward(), so one run has one setting.
**/
int8_t motorCtrlSetAngleLead(bool enable) {
    if ((gMotorCtrlState != eMOTORCTRL_IDLE) || (gMotorCtrlRequest != eMOTORCTRL_REQUEST_NONE)) {
        return MOTORCTRL_ERR_STATE;
    }
    gMotorCtrlAngleLeadOn = enable;
    return MOTORCTRL_OK;
}

/**
* @brief  : Request open-loop rotation from standstill, through CALIB and CHARGE.
* @param  : targetMilliHz Signed electrical frequency in mHz, negative for reverse.
* @param  : milliVoltPerHz V/F slope, 0 to MOTORCTRL_SPIN_MV_PER_HZ_MAX; 0 keeps the voltage fixed.
* @return : MOTORCTRL_ERR_FREQUENCY, MOTORCTRL_ERR_VOLTAGE or the startup request result.
* @note   : Main loop only. Reject zero and aliased frequencies before arming ADC, and
*           a target whose voltage would pass MOTORCTRL_HOLD_UD_MAX_MV.
**/
int8_t motorCtrlRequestSpin(int32_t targetMilliHz, int32_t milliVoltPerHz) {
    const int32_t lLimit = (int32_t)(BSPPWM_PERIOD_HZ * MOTORCTRL_MILLIHZ_PER_HZ / 2U);
    const int32_t lCountsPerMilliHz = (int32_t)(BSPPWM_PERIOD_HZ / MOTORCTRL_MILLIHZ_PER_HZ);

    if ((targetMilliHz == 0) || (targetMilliHz <= -lLimit) || (targetMilliHz >= lLimit)) {
        return MOTORCTRL_ERR_FREQUENCY;
    }
    if ((milliVoltPerHz < 0) || (milliVoltPerHz > MOTORCTRL_SPIN_MV_PER_HZ_MAX) ||
        (((int64_t)((targetMilliHz < 0) ? -targetMilliHz : targetMilliHz) * milliVoltPerHz) >
         ((int64_t)(MOTORCTRL_HOLD_UD_MAX_MV - MOTORCTRL_OPEN_LOOP_UD_MV) * (int64_t)MOTORCTRL_MILLIHZ_PER_HZ))) {
        return MOTORCTRL_ERR_VOLTAGE;
    }
    return motorCtrlPostStartup(eMOTORCTRL_REQUEST_SPIN, 0.0f, 0.0f, 0.0f, targetMilliHz * lCountsPerMilliHz,
                                (float)milliVoltPerHz / ((float)MOTORCTRL_MV_PER_V * (float)BSPPWM_PERIOD_HZ), NULL);
}

/**
* @brief  : Abort CALIB, CHARGE or RUN, or cancel a pending startup, on the next beat.
* @param  : None
* @return : MOTORCTRL_OK, MOTORCTRL_ERR_ADC_OFF or MOTORCTRL_ERR_FAULT.
* @note   : Main loop only. Test and post together so STOP cannot replace CLEAR.
**/
int8_t motorCtrlRequestStop(void) {
    const uint32_t lPrimask = __get_PRIMASK();
    int8_t lRet = MOTORCTRL_OK;

    __disable_irq();
    if (gMotorCtrlState == eMOTORCTRL_FAULT) {
        lRet = MOTORCTRL_ERR_FAULT;
    } else if (bspAdcIsRunning() == 0U) {
        lRet = MOTORCTRL_ERR_ADC_OFF;
    } else {
        gMotorCtrlRequest = eMOTORCTRL_REQUEST_STOP;
    }
    __set_PRIMASK(lPrimask);
    return lRet;
}

/**
* @brief  : Request a manual capture.
* @param  : None
* @return : MOTORCTRL_OK, MOTORCTRL_ERR_ADC_OFF or MOTORSCOPE_ERR_*.
**/
int8_t motorCtrlRequestCapture(void) {
    int8_t lResult;

    if (bspAdcIsRunning() == 0U) {
        return MOTORCTRL_ERR_ADC_OFF;
    }
    lResult = motorScopeRequestCapture();
    return (lResult == MOTORSCOPE_OK) ? MOTORCTRL_OK : lResult;
}

/**
* @brief  : Put the raw AS5600 angle, its age and VBUS in the 1 kHz stream instead of ia, ib and theta.
* @param  : enable True for the raw angle, false for the phase currents.
* @return : MOTORCTRL_OK, a motorCtrlStopSampling() or motorCtrlStartSampling() error, or MOTORSCOPE_ERR_OFF.
* @note   : Main loop only, in IDLE. The channel names change, so a running ADC is
*           stopped around the switch and started again.
**/
int8_t motorCtrlSetRawAngleStream(bool enable) {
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
* @brief  : Snapshot raw counts and phase currents from the same PWM period.
* @param  : None
* @return : Latest sample. Currents are in A only when currentValid is true.
* @note   : Main loop. Mask JEOS for the multi-field copy.
**/
stMotorCtrlSample motorCtrlGetSample(void) {
    const uint32_t lPrimask = __get_PRIMASK();
    stMotorCtrlSample lSample;

    __disable_irq();
    lSample = gMotorCtrlSample;
    __set_PRIMASK(lPrimask);
    return lSample;
}

/**
* @brief  : Turn a completed CALIB batch into the active offset, once per CALIB.
* @param  : None
* @return : True if a new offset was published.
* @note   : Main loop only. Keep the previous offset until all three unrounded means
*           are ready, and replace it with JEOS masked.
**/
static bool motorCtrlPublishOffset(void) {
    stMotorStatsResult lResult;
    uint32_t lPrimask;
    bool lPublished = false;

    if ((gMotorCtrlState != eMOTORCTRL_CALIB) || gMotorCtrlOffsetPublished ||
        !motorStatsGetResult(&lResult)) {
        return false;
    }
    lPrimask = __get_PRIMASK();
    __disable_irq();
    if (gMotorCtrlState == eMOTORCTRL_CALIB) {      /* STOP or a trip may have ended it */
        gMotorCtrlOffset.a = lResult.mean[0];
        gMotorCtrlOffset.b = lResult.mean[1];
        gMotorCtrlOffset.c = lResult.mean[2];
        gMotorCtrlSample.currentValid = false;      /* The snapshot used the old offset */
        motorScopeRestartStream();                  /* Never mix two offsets in a frame */
        gMotorCtrlOffsetValid = true;
        gMotorCtrlOffsetPublished = true;           /* Publish last */
        lPublished = true;
    }
    __set_PRIMASK(lPrimask);
    if (lPublished) {
        gMotorCtrlCalib = lResult;
    }
    return lPublished;
}

/**
* @brief  : Show the current measurement state and the latest completed results.
* @param  : None
* @return : None
* @note   : Main loop only.
**/
void motorCtrlPrintAdcStats(void) {
    if (motorStatsIsCollecting()) {
        LOG_I(gMotorCtrlTag, "adc offset: collecting%s", gMotorCtrlOffsetValid ? " (showing previous result)" : "");
    } else {
        (void)motorCtrlPublishOffset();
        if (!gMotorCtrlOffsetValid) {
            LOG_I(gMotorCtrlTag, "adc offset: no completed measurement");
        }
    }
    if (gMotorCtrlOffsetValid) {
        motorStatsLog(&gMotorCtrlCalib, gMotorCtrlVoltsPerCount);
    }
}

/**
* @brief  : Compare the zero measured by the last good ALIGN with the fixed one in use.
* @param  : zero Measured electrical zero in radians.
* @param  : valid True after at least one successful alignment since boot.
* @return : None
* @note   : Main loop only, after snapshotting both fields with JEOS masked.
**/
static void motorCtrlLogAlignment(float zero, bool valid) {
    const long lTurn = (long)MOTORCTRL_MDEG_PER_TURN;
    const long lZero = (long)(zero * (MOTORCTRL_MDEG_PER_TURN / MOTORCTRL_TWO_PI) + 0.5f);
    long lDiff = lZero - MOTORCTRL_ELEC_ZERO_MDEG;

    if (!valid) {
        LOG_I(gMotorCtrlTag, "electrical zero %ld mdeg (fixed), no align check since boot", MOTORCTRL_ELEC_ZERO_MDEG);
        return;
    }
    if (lDiff > (lTurn / 2L)) {
        lDiff -= lTurn;
    }
    LOG_I(gMotorCtrlTag, "electrical zero %ld mdeg (fixed), align check %ld mdeg, difference %ld mdeg",
          MOTORCTRL_ELEC_ZERO_MDEG, lZero, lDiff);
    if ((lDiff > MOTORCTRL_ALIGN_DIFF_MDEG) || (lDiff < -MOTORCTRL_ALIGN_DIFF_MDEG)) {
        LOG_W(gMotorCtrlTag, "align check: zero is off, check the motor and the magnet before motor iq");
    }
}

/**
* @brief  : Print live state and the last trip even after a successful clear.
* @param  : None
* @return : None
* @note   : Main loop only. Snapshot the whole record before logging.
**/
void motorCtrlPrintState(void) {
    static const char *const lNames[] = {"IDLE", "CALIB", "CHARGE", "RUN", "FAULT"};
    const uint32_t lPrimask = __get_PRIMASK();
    stMotorCtrlFault lFault;
    eMotorCtrlState lState;
    float lAlignZero;
    bool lAlignValid;

    __disable_irq();
    lState = gMotorCtrlState;
    lFault = gMotorCtrlLastFault;
    lAlignZero = gMotorCtrlAlignZero;
    lAlignValid = gMotorCtrlAlignValid;
    __set_PRIMASK(lPrimask);

    if ((uint32_t)lState >= (sizeof(lNames) / sizeof(lNames[0]))) {
        LOG_E(gMotorCtrlTag, "invalid motor state %lu", (unsigned long)lState);
    } else {
        LOG_I(gMotorCtrlTag, "state=%s fault=0x%02lX feedforward=%s lead=%s", lNames[lState],
              (unsigned long)((lState == eMOTORCTRL_FAULT) ? lFault.mask : 0U), gMotorCtrlFeedForwardOn ? "on" : "off",
              gMotorCtrlAngleLeadOn ? "on" : "off");
        LOG_I(gMotorCtrlTag, "speed loop: iq limit %ld mA, ramp %ld rpm/s",
              lroundf(gMotorCtrlSpeedIqMaxRequest * (float)MOTORCTRL_MA_PER_A),
              lroundf(gMotorCtrlSpeedMaxStepRequest * (MOTORCTRL_SECONDS_PER_MIN / MOTORCTRL_TWO_PI / MOTORCTRL_SPEED_PERIOD_S)));
    }
    if ((lState == eMOTORCTRL_RUN) && (gMotorCtrlPosted == eMOTORCTRL_REQUEST_SPEED)) {
        const float lRpm = MOTORCTRL_SECONDS_PER_MIN / MOTORCTRL_TWO_PI;

        LOG_I(gMotorCtrlTag, "speed target=%ld command=%ld measured=%ld rpm, iq reference=%ld mA",
              lroundf(gMotorCtrlSpeedTarget * lRpm), lroundf(gMotorCtrlSpeedCommand * lRpm),
              lroundf(gMotorCtrlSpeedMeas * lRpm), lroundf(gMotorCtrlSpeedIqRef * (float)MOTORCTRL_MA_PER_A));
    }
    if ((lState == eMOTORCTRL_RUN) && (gMotorCtrlPosted == eMOTORCTRL_REQUEST_POSITION)) {
        const float lMdeg = MOTORCTRL_MDEG_PER_TURN / MOTORCTRL_TWO_PI;

        LOG_I(gMotorCtrlTag, "position target=%ld plan=%ld measured=%ld mdeg, iq reference=%ld mA",
              lroundf(gMotorCtrlPosTarget * lMdeg), lroundf(gMotorCtrlPosPlan * lMdeg),
              lroundf(gMotorCtrlPosMeas * lMdeg), lroundf(gMotorCtrlSpeedIqRef * (float)MOTORCTRL_MA_PER_A));
    }
    motorCtrlLogAlignment(lAlignZero, lAlignValid);
    if (lFault.mask == 0U) {
        return;
    }
    LOG_I(gMotorCtrlTag, "last trip=0x%02lX VBUS=%lu mV capture=%s (%d)",
          (unsigned long)lFault.mask, (unsigned long)(lFault.sample.vbus * MOTORCTRL_MV_PER_V),
          (lFault.captureResult == SCOPE_OK) ? "triggered" : "rejected", lFault.captureResult);
    if (lFault.sample.currentValid) {
        LOG_I(gMotorCtrlTag, "trip U=%ld V=%ld W=%ld mA",
              (long)(lFault.sample.current.a * MOTORCTRL_MA_PER_A),
              (long)(lFault.sample.current.b * MOTORCTRL_MA_PER_A),
              (long)(lFault.sample.current.c * MOTORCTRL_MA_PER_A));
    } else {
        LOG_I(gMotorCtrlTag, "trip before offset: raw U=%u V=%u W=%u",
              (unsigned int)lFault.sample.raw.u, (unsigned int)lFault.sample.raw.v,
              (unsigned int)lFault.sample.raw.w);
    }
    if ((lFault.mask & MOTORCTRL_FAULT_SYNC) != 0U) {
        LOG_I(gMotorCtrlTag, "trip lost step: command %ld, rotor %ld electrical mdeg",
              (long)(lFault.sample.theta * (MOTORCTRL_MDEG_PER_TURN / MOTORCTRL_TWO_PI)),
              (long)(lFault.sample.thetaE * (MOTORCTRL_MDEG_PER_TURN / MOTORCTRL_TWO_PI)));
    }
    if ((lFault.mask & MOTORCTRL_FAULT_OVERSPEED) != 0U) {
        LOG_I(gMotorCtrlTag, "trip speed %ld electrical mHz, limit %ld",
              (long)(lFault.sample.omegaE * ((float)MOTORCTRL_MILLIHZ_PER_HZ / MOTORCTRL_TWO_PI)),
              (long)(MOTORPROTECT_OVERSPEED_HZ * (float)MOTORCTRL_MILLIHZ_PER_HZ));
    }
}

/**
* @brief  : Describe all instantaneous limits that blocked a request.
* @param  : what Text in front of each reason.
* @param  : mask JEOS decision for this request, zero prints nothing.
* @return : None
* @note   : Fixed point, because LOG_* has no %f.
**/
static void motorCtrlLogLimits(const char *what, uint32_t mask) {
    if ((mask & MOTORCTRL_FAULT_OC_MASK) != 0U) {
        LOG_W(gMotorCtrlTag, "%s:%s%s%s overcurrent > %lu mA", what,
              ((mask & MOTORCTRL_FAULT_OC_U) != 0U) ? " U" : "",
              ((mask & MOTORCTRL_FAULT_OC_V) != 0U) ? " V" : "",
              ((mask & MOTORCTRL_FAULT_OC_W) != 0U) ? " W" : "",
              (unsigned long)(MOTORPROTECT_OC_A * MOTORCTRL_MA_PER_A + 0.5f));
    }
    if ((mask & (MOTORCTRL_FAULT_UV | MOTORCTRL_FAULT_OV)) != 0U) {
        const bool lLow = (mask & MOTORCTRL_FAULT_UV) != 0U;
        const float lLimit = lLow ? MOTORPROTECT_UV_V : MOTORPROTECT_OV_V;
        const unsigned long lMv = (unsigned long)(lLimit * MOTORCTRL_MV_PER_V + 0.5f);

        LOG_W(gMotorCtrlTag, "%s: VBUS %c %lu.%03lu V", what, lLow ? '<' : '>',
              lMv / MOTORCTRL_MV_PER_V, lMv % MOTORCTRL_MV_PER_V);
    }
    if ((mask & MOTORCTRL_FAULT_OVERSPEED) != 0U) {
        LOG_W(gMotorCtrlTag, "%s: rotor still above %lu electrical Hz", what, (unsigned long)MOTORPROTECT_OVERSPEED_HZ);
    }
}

/**
* @brief  : Consume completed JEOS replies without writing the producer's counters.
* @param  : None
* @return : None
* @note   : Main only. Snapshot each reply with its sequence, then log unmasked.
*           A successful clear may already have been followed by a new trip.
**/
static void motorCtrlReportEvents(void) {
    const uint32_t lPrimask = __get_PRIMASK();
    uint32_t lClearSeq;
    uint32_t lBlocked;
    uint32_t lPrepSeq;
    uint32_t lPrepBlocked;
    uint32_t lTripSeq;
    uint32_t lHoldCaptureMisses;
    uint32_t lAlignSeq;
    int8_t lAlignResult;
    int32_t lAlignMove;
    float lAlignZero;

    __disable_irq();
    lClearSeq = gMotorCtrlClearSeq;
    lBlocked = gMotorCtrlClearBlocked;
    lPrepSeq = gMotorCtrlPrepSeq;
    lPrepBlocked = gMotorCtrlPrepBlocked;
    lTripSeq = gMotorCtrlTripSeq;
    lHoldCaptureMisses = gMotorCtrlHoldCaptureMisses;
    lAlignSeq = gMotorCtrlAlignSeq;
    lAlignResult = gMotorCtrlAlignResult;
    lAlignMove = gMotorCtrlAlignMove;
    lAlignZero = gMotorCtrlAlignZero;
    __set_PRIMASK(lPrimask);

    if (lAlignSeq != gMotorCtrlSeenAlignSeq) {
        gMotorCtrlSeenAlignSeq = lAlignSeq;
        if (lAlignResult == MOTORCTRL_OK) {
            motorCtrlLogAlignment(lAlignZero, true);
            LOG_I(gMotorCtrlTag, "align: rotor moved %ld counts from +90 to 0 degrees", (long)lAlignMove);
        } else if (lAlignResult == MOTORCTRL_ERR_ALIGN_TIMEOUT) {
            LOG_W(gMotorCtrlTag, "align timed out after %u ms", MOTORCTRL_ALIGN_TIMEOUT_MS);
        } else if (lAlignResult == MOTORCTRL_ERR_ALIGN_MOVE) {
            LOG_W(gMotorCtrlTag, "align failed: rotor moved %ld counts, expected %ld to %ld",
                  (long)lAlignMove, (long)MOTORCTRL_ALIGN_MOVE_MIN, (long)MOTORCTRL_ALIGN_MOVE_MAX);
        } else {
            LOG_W(gMotorCtrlTag, "align aborted: AS5600 offline or stale");
        }
    }
    if (lClearSeq != gMotorCtrlSeenClearSeq) {
        gMotorCtrlSeenClearSeq = lClearSeq;
        if (lBlocked == 0U) {
            LOG_I(gMotorCtrlTag, "fault cleared to IDLE");
        }
        motorCtrlLogLimits("clear rejected", lBlocked);
    }
    if (lPrepSeq != gMotorCtrlSeenPrepSeq) {
        gMotorCtrlSeenPrepSeq = lPrepSeq;
        LOG_W(gMotorCtrlTag, "start given up after %u ms, back to IDLE", MOTORCTRL_PREP_TIMEOUT_MS);
        motorCtrlLogLimits("start given up", lPrepBlocked);
    }
    if (lHoldCaptureMisses != gMotorCtrlSeenHoldCaptureMisses) {
        gMotorCtrlSeenHoldCaptureMisses = lHoldCaptureMisses;
        LOG_W(gMotorCtrlTag, "hold or step capture rejected: scope busy or unavailable");
    }
    if (lTripSeq != gMotorCtrlSeenTripSeq) {
        gMotorCtrlSeenTripSeq = lTripSeq;
        motorCtrlPrintState();
    }
}

/**
* @brief  : Request one recovery check. No request carries over into a future trip.
* @param  : None
* @return : MOTORCTRL_OK if posted, MOTORCTRL_ERR_CLEAR or MOTORCTRL_ERR_ADC_OFF otherwise.
* @note   : Main is the only requester. With no pending request FAULT cannot
*           change until we post CLEAR, so no masking is needed. Drain the previous
*           reply first so two requests between polls cannot overwrite an unread one.
**/
int8_t motorCtrlRequestClear(void) {
    if ((gMotorCtrlRequest != eMOTORCTRL_REQUEST_NONE) || (gMotorCtrlState != eMOTORCTRL_FAULT)) {
        return MOTORCTRL_ERR_CLEAR;
    }
    /* A failed ADC restart leaves no JEOS to consume this request. */
    if (bspAdcIsRunning() == 0U) {
        return MOTORCTRL_ERR_ADC_OFF;
    }
    motorCtrlReportEvents();
    gMotorCtrlRequest = eMOTORCTRL_REQUEST_CLEAR;
    return MOTORCTRL_OK;
}

/**
* @brief  : Publish a finished calibration and log deferred JEOS replies.
* @param  : None
* @return : None
* @note   : Main loop only, every system task period.
**/
void motorCtrlRun(void) {
    if (motorCtrlPublishOffset()) {
        motorStatsLog(&gMotorCtrlCalib, gMotorCtrlVoltsPerCount);
    }
    motorCtrlReportEvents();
}

/**************************End of file********************************/
