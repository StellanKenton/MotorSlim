/************************************************************************************
* @file     : motorctrl.c
* @brief    : Motor control core.
* @details  : The ADC JEOS handler (20 kHz, priority 0) runs one beat per PWM period:
*             read and convert -> rotor angle, id and iq -> protect and step the state
*             machine -> statistics -> scope -> timing. Ownership:
*             - JEOS alone changes the state, MOE, CCR1-3 and the fault record. What a run
*               does is in motormode.c, which only returns an outcome.
*             - The main loop posts at most one request; JEOS consumes it on the next
*               beat, also when it rejects it or trips. The arguments of a start
*               are written before the request, in the same masked section.
*             - JEOS answers through counters, see stMotorCtrlReplies; motorreport.c
*               logs them.
*             - The main loop publishes ADC offsets with IRQs masked.
* @author   : Stellan
* @date     : 2026-12-16
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "motorctrl.h"

#include <stddef.h>
#include "stm32g4xx.h"

#include "bspcordic.h"
#include "bsppwm.h"
#include "bsptick.h"
#include "log.h"
#include "motorangle.h"
#include "motorfoc.h"
#include "motormode.h"
#include "motorprotect.h"
#include "motorscope.h"
#include "motorservo.h"
#include "motorstats.h"
#include "motortiming.h"

static const char *const gMotorCtrlTag = "motorctrl";

/* State machine: JEOS writes; the main loop reads and posts requests. */
static volatile eMotorCtrlState gMotorCtrlState = eMOTORCTRL_IDLE;
static volatile eMotorCtrlRequest gMotorCtrlRequest = eMOTORCTRL_REQUEST_NONE;
static volatile stMotorCtrlArgs gMotorCtrlArgs;         /* Main writes with START: the last accepted one */
static volatile stMotorCtrlFault gMotorCtrlLastFault;   /* JEOS writes, main reads, like the next two */
static volatile stMotorCtrlReplies gMotorCtrlReplies;
static volatile stMotorCtrlSample gMotorCtrlSample;     /* Latest beat */
static uint32_t gMotorCtrlPrepMs;                       /* JEOS only: when the start was taken */
static uint32_t gMotorCtrlChargeTicks;                  /* JEOS only: beats left in CHARGE */

/* Conversion: the scales are set once before arming the ADC; the main loop publishes a
   complete offset with IRQs masked. */
static float gMotorCtrlVoltsPerCount;
static float gMotorCtrlAmpsPerCount;
static volatile stFocMathAbc gMotorCtrlOffset;          /* U/V/W means in raw counts */
static volatile bool gMotorCtrlOffsetValid;             /* At least one since boot */
static volatile bool gMotorCtrlOffsetPublished;         /* In this CALIB; JEOS clears it at entry */
static stMotorStatsResult gMotorCtrlCalib;              /* Main only: result behind the offset */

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
        motorModeStart();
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
    gMotorCtrlReplies.tripCount++;
}

/**
* @brief  : Act on the outcome of a mode.
* @param  : outcome MOTORCTRL_BEAT_* or fault bits.
* @param  : sample This beat.
* @return : True if the run goes on.
* @note   : JEOS only.
**/
static bool motorCtrlGoesOn(uint32_t outcome, const stMotorCtrlSample *sample) {
    if (outcome == MOTORCTRL_BEAT_OK) {
        return true;
    }
    if (outcome == MOTORCTRL_BEAT_DONE) {
        motorCtrlEnter(eMOTORCTRL_IDLE);
    } else {
        motorCtrlTrip(outcome, sample);
    }
    return false;
}

/**
* @brief  : IDLE: take the posted start.
* @param  : None
* @return : None
* @note   : JEOS only.
**/
MOTORCTRL_FLASH_CODE static void motorCtrlTakeStart(void) {
    gMotorCtrlPrepMs = bspTickGetMs();
    motorModeConfigure(&gMotorCtrlArgs);
    motorCtrlEnter(eMOTORCTRL_CALIB);
}

/**
* @brief  : CALIB: wait for a sample with the new offset, and for every limit in range.
* @param  : sample This beat.
* @param  : limits Limits violated on this beat.
* @return : None
* @note   : JEOS only. UV and overspeed do not trip with MOE off, so a low bus or a rotor
*           still coasting too fast waits here. That must end: the motor would start by
*           itself whenever the limits clear. OFFSET never turns the outputs on, so it
*           waits for neither.
**/
MOTORCTRL_FLASH_CODE static void motorCtrlCalib(stMotorCtrlSample *sample, uint32_t limits) {
    const bool lHasRun = motorModeHasRun();

    if (lHasRun && ((uint32_t)(bspTickGetMs() - gMotorCtrlPrepMs) >= MOTORCTRL_PREP_TIMEOUT_MS)) {
        motorCtrlEnter(eMOTORCTRL_IDLE);
        gMotorCtrlReplies.prepBlocked = limits;
        gMotorCtrlReplies.prepCount++;
        return;
    }
    if (!motorCtrlGoesOn(motorModePrepare(sample), sample)) {
        return;
    }
    if (gMotorCtrlOffsetPublished && sample->currentValid && (!lHasRun || (limits == 0U))) {
        motorCtrlEnter(lHasRun ? eMOTORCTRL_CHARGE : eMOTORCTRL_IDLE);
    }
}

/**
* @brief  : CHARGE: all low sides on, to fill the bootstrap capacitors.
* @param  : sample This beat.
* @return : None
* @note   : JEOS only. The entry beat starts interval 1, so RUN begins 200 periods after MOE.
**/
MOTORCTRL_FLASH_CODE static void motorCtrlCharge(stMotorCtrlSample *sample) {
    if (!motorCtrlGoesOn(motorModePrepare(sample), sample)) {
        return;
    }
    gMotorCtrlChargeTicks--;
    if (gMotorCtrlChargeTicks == 0U) {
        motorCtrlEnter(eMOTORCTRL_RUN);
    }
}

/**
* @brief  : FAULT: answer a clear request.
* @param  : limits Limits violated on this beat: one bad bus sample refuses.
* @return : None
* @note   : JEOS only.
**/
MOTORCTRL_FLASH_CODE static void motorCtrlAnswerClear(uint32_t limits) {
    gMotorCtrlReplies.clearBlocked = limits;
    if (limits == 0U) {
        motorCtrlEnter(eMOTORCTRL_IDLE);
    }
    gMotorCtrlReplies.clearCount++;
}

/**
* @brief  : Tell whether a start is in progress or running.
* @param  : state State to test.
* @return : True for CALIB, CHARGE and RUN.
**/
static inline bool motorCtrlIsStarted(eMotorCtrlState state) {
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
    const eMotorCtrlState lState = gMotorCtrlState;
    const eMotorCtrlRequest lRequest = gMotorCtrlRequest;
    const uint32_t lLimits = motorProtectLimits(sample);
    const bool lOutputOn = (lState == eMOTORCTRL_CHARGE) || (lState == eMOTORCTRL_RUN);
    const uint32_t lTrip = (lState == eMOTORCTRL_FAULT) ? 0U : motorProtectQualify(lLimits, lOutputOn);

    gMotorCtrlRequest = eMOTORCTRL_REQUEST_NONE;
    if (lTrip != 0U) {
        motorCtrlTrip(lTrip, sample);
        return;
    }
    if ((lRequest == eMOTORCTRL_REQUEST_STOP) && motorCtrlIsStarted(lState)) {
        motorCtrlEnter(eMOTORCTRL_IDLE);
        return;
    }
    switch (lState) {
    case eMOTORCTRL_IDLE:
        if (lRequest == eMOTORCTRL_REQUEST_START) {
            motorCtrlTakeStart();
        }
        break;
    case eMOTORCTRL_CALIB:
        motorCtrlCalib(sample, lLimits);
        break;
    case eMOTORCTRL_CHARGE:
        motorCtrlCharge(sample);
        break;
    case eMOTORCTRL_RUN:
        (void)motorCtrlGoesOn(motorModeRun(sample), sample);
        break;
    case eMOTORCTRL_FAULT:
        if (lRequest == eMOTORCTRL_REQUEST_CLEAR) {
            motorCtrlAnswerClear(lLimits);
        }
        break;
    default:
        motorCtrlTrip(MOTORCTRL_FAULT_STATE, sample);
        break;
    }
}

/**
* @brief  : Read the ADC and convert to V and A.
* @param  : sample Destination, the command channels are zeroed.
* @return : None
* @note   : JEOS only. Currents stay zero until the first offset is published.
**/
static inline void motorCtrlConvert(stMotorCtrlSample *sample) {
    bspAdcReadRaw(&sample->raw);
    sample->vbus = (float)sample->raw.vbus * gMotorCtrlVoltsPerCount;
    sample->currentValid = gMotorCtrlOffsetValid;
    if (sample->currentValid) {
        const float lK = gMotorCtrlAmpsPerCount;

        /* Minus: positive phase current (into the motor) flows up through its
           low-side shunt during the zero vector, so the amplifier reads below
           the offset. See hardware.md 4.1. */
        sample->current.a = -((float)sample->raw.u - gMotorCtrlOffset.a) * lK;
        sample->current.b = -((float)sample->raw.v - gMotorCtrlOffset.b) * lK;
        sample->current.c = -((float)sample->raw.w - gMotorCtrlOffset.c) * lK;
    } else {
        sample->current = (stFocMathAbc){0.0f, 0.0f, 0.0f};
    }
    sample->theta = 0.0f;
    sample->ud = 0.0f;
    sample->uq = 0.0f;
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
    motorCtrlConvert(&lSample);
    motorAngleEstimate(&lSample, lStart);
    motorFocMeasure(&lSample);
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
* @brief  : Set up the conversion scales, the modules below and the JEOS handler.
* @param  : None
* @return : None
* @note   : Main loop, after bspAdcInit() succeeds and before arming the ADC.
**/
void motorCtrlInit(void) {
    const float lVddaV = (float)bspAdcGetVddaMv() / MOTORCTRL_MV_PER_V;

    gMotorCtrlVoltsPerCount = lVddaV / MOTORCTRL_ADC_FULL_SCALE * MOTORCTRL_VBUS_DIVIDER;
    gMotorCtrlAmpsPerCount = lVddaV / MOTORCTRL_ADC_FULL_SCALE / (MOTORCTRL_SHUNT_OHM * MOTORCTRL_CURRENT_GAIN);
    motorAngleInit();
    motorServoInit();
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

    if (!motorCtrlIsIdle()) {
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
* @brief  : Hand a start over to JEOS, which goes through CALIB and CHARGE to RUN.
* @param  : args Mode and arguments, already checked by motorrequest.c.
* @return : MOTORCTRL_OK, MOTORCTRL_ERR_STATE or MOTORCTRL_ERR_ADC_START.
* @note   : Main loop only. Starts the ADC if needed. Arguments and request are published
*           together: a refused start cannot change the arguments of an accepted one.
**/
int8_t motorCtrlPostStart(const stMotorCtrlArgs *args) {
    int8_t lRet;
    uint32_t lPrimask;

    if ((args == NULL) || ((uint32_t)args->mode >= (uint32_t)eMOTORCTRL_MODE_COUNT)) {
        return MOTORCTRL_ERR_STATE;
    }
    lRet = motorCtrlStartSampling();
    if (lRet != MOTORCTRL_OK) {
        return lRet;
    }
    lPrimask = __get_PRIMASK();
    __disable_irq();
    if (motorCtrlIsIdle()) {
        gMotorCtrlArgs = *args;
        gMotorCtrlRequest = eMOTORCTRL_REQUEST_START;
    } else {
        lRet = MOTORCTRL_ERR_STATE;
    }
    __set_PRIMASK(lPrimask);
    return lRet;
}

/**
* @brief  : Abort CALIB, CHARGE or RUN, or cancel a pending start, on the next beat.
* @param  : None
* @return : MOTORCTRL_OK, MOTORCTRL_ERR_ADC_OFF or MOTORCTRL_ERR_FAULT.
* @note   : Main loop only. Test and post together so STOP cannot replace CLEAR.
**/
int8_t motorCtrlPostStop(void) {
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
* @brief  : Ask JEOS to clear the latched fault.
* @param  : None
* @return : MOTORCTRL_OK if posted, MOTORCTRL_ERR_CLEAR or MOTORCTRL_ERR_ADC_OFF otherwise.
* @note   : Main is the only requester. With no pending request FAULT cannot change until
*           CLEAR is posted, so no masking is needed.
**/
int8_t motorCtrlPostClear(void) {
    if ((gMotorCtrlRequest != eMOTORCTRL_REQUEST_NONE) || (gMotorCtrlState != eMOTORCTRL_FAULT)) {
        return MOTORCTRL_ERR_CLEAR;
    }
    /* A failed ADC restart leaves no JEOS to consume this request. */
    if (bspAdcIsRunning() == 0U) {
        return MOTORCTRL_ERR_ADC_OFF;
    }
    gMotorCtrlRequest = eMOTORCTRL_REQUEST_CLEAR;
    return MOTORCTRL_OK;
}

/**
* @brief  : Tell whether a start would be accepted now.
* @param  : None
* @return : True in IDLE with no request pending.
* @note   : Main loop only. JEOS leaves IDLE on a request from this loop or on a trip.
**/
bool motorCtrlIsIdle(void) {
    return (gMotorCtrlState == eMOTORCTRL_IDLE) && (gMotorCtrlRequest == eMOTORCTRL_REQUEST_NONE);
}

/**
* @brief  : Tell whether this mode is starting or running.
* @param  : mode Mode to test.
* @return : True in CALIB, CHARGE and RUN of that mode.
* @note   : Main loop only. Outside IDLE the last accepted start is the one JEOS runs.
**/
bool motorCtrlIsActive(eMotorCtrlMode mode) {
    return motorCtrlIsStarted(gMotorCtrlState) && (gMotorCtrlArgs.mode == mode);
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
* @brief  : Copy the state, the last trip and the replies of JEOS.
* @param  : status Destination.
* @return : None
* @note   : Main loop only. Mask JEOS for the multi-field copy.
**/
void motorCtrlGetStatus(stMotorCtrlStatus *status) {
    const uint32_t lPrimask = __get_PRIMASK();

    if (status == NULL) {
        return;
    }
    __disable_irq();
    status->state = gMotorCtrlState;
    status->mode = gMotorCtrlArgs.mode;
    status->fault = gMotorCtrlLastFault;
    status->replies = gMotorCtrlReplies;
    __set_PRIMASK(lPrimask);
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
* @brief  : Publish and log a finished calibration.
* @param  : None
* @return : None
* @note   : Main loop only, every system task period. CALIB waits for this.
**/
void motorCtrlRun(void) {
    if (motorCtrlPublishOffset()) {
        motorStatsLog(&gMotorCtrlCalib, gMotorCtrlVoltsPerCount);
    }
}

/**************************End of file********************************/
