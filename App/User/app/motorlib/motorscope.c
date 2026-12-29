/************************************************************************************
* @file     : motorscope.c
* @brief    : Scope stream and capture fed from the ADC JEOS handler.
* @details  : Ownership: only JEOS or the TIM6 test loop may write the scope, chosen
*             by FOCDEBUG_FAST_LOOP_ENABLE. The main loop arms the capture first,
*             then posts one manual request; JEOS triggers on the first ready beat.
*             A trip triggers at once (motorScopeTriggerNow) and cancels any request.
* @author   : Stellan
* @date     : 2026-12-18
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "motorscope.h"

#include <stdbool.h>
#include <string.h>
#include "stm32g4xx.h"

#include "as5600.h"
#include "bsppwm.h"
#include "bsptick.h"
#include "focdebug.h"
#include "log.h"
#include "scope.h"

static const char *const gMotorScopeTag = "motorscope";
static const float gMotorScopeScales[MOTORSCOPE_CHANNELS] = {
    [MOTORSCOPE_CH_IA] = MOTORSCOPE_SCALE_A,
    [MOTORSCOPE_CH_IB] = MOTORSCOPE_SCALE_A,
    [MOTORSCOPE_CH_THETA] = MOTORSCOPE_SCALE_RAD,
    [MOTORSCOPE_CH_THETA_E] = MOTORSCOPE_SCALE_RAD,
    [MOTORSCOPE_CH_ID] = MOTORSCOPE_SCALE_A,
    [MOTORSCOPE_CH_IQ] = MOTORSCOPE_SCALE_A,
    [MOTORSCOPE_CH_UD] = MOTORSCOPE_SCALE_V,
    [MOTORSCOPE_CH_UQ] = MOTORSCOPE_SCALE_V
};
static bool gMotorScopeReady;                               /* Main loop only */
static volatile bool gMotorScopeCaptureRequest = false;     /* Main sets, JEOS clears */
static volatile uint32_t gMotorScopeStreamCount = 0U;       /* Main may zero it to drop a window */
static float gMotorScopeStreamSum[MOTORSCOPE_CHANNELS];     /* JEOS only */
static volatile bool gMotorScopeRawAngle = false;           /* Main writes with the ADC stopped */
static float gMotorScopeUsPerCycle;                         /* Set once at init */

/**
* @brief  : Configure the stream (1 ms frames) and the capture (one PWM period).
* @param  : None
* @return : None
* @note   : Main loop, once, before the ADC is armed.
**/
void motorScopeInit(void) {
    const uint32_t lPeriodUs = MOTORSCOPE_HZ_PER_MHZ / BSPPWM_PERIOD_HZ;
    int8_t lRet;

    if (FOCDEBUG_FAST_LOOP_ENABLE != 0U) {   /* The TIM6 test loop owns the scope. */
        return;
    }
    gMotorScopeUsPerCycle = (float)MOTORSCOPE_HZ_PER_MHZ / (float)SystemCoreClock;
    lRet = scopeConfig(MOTORSCOPE_NAMES, MOTORSCOPE_CHANNELS, lPeriodUs * MOTORSCOPE_STREAM_DECIMATION);
    if (lRet == SCOPE_OK) {
        lRet = scopeCaptureConfig(MOTORSCOPE_NAMES, MOTORSCOPE_CHANNELS, lPeriodUs, gMotorScopeScales);
    }
    if (lRet != SCOPE_OK) {
        LOG_E(gMotorScopeTag, "scope config failed (%d)", lRet);
        return;
    }
    gMotorScopeReady = true;
}

/**
* @brief  : Keep rolling history for the next manual or fault trigger.
* @param  : None
* @return : None
* @note   : Main loop, before ADC start and after an upload releases the buffer.
**/
void motorScopeArm(void) {
    int8_t lRet;

    if (!gMotorScopeReady || (scopeCaptureGetState() != eSCOPE_CAPTURE_IDLE)) {
        return;
    }
    lRet = scopeCaptureArm(MOTORSCOPE_CAPTURE_PRE);
    if (lRet != SCOPE_OK) {
        gMotorScopeReady = false;
        LOG_W(gMotorScopeTag, "capture unavailable (%d)", lRet);
    }
}

/**
* @brief  : Drop the partial stream window, the pending request and the history.
* @param  : None
* @return : None
* @note   : Main loop, with the ADC stopped. The buffer stays idle until the next start.
**/
void motorScopeCancel(void) {
    if (FOCDEBUG_FAST_LOOP_ENABLE != 0U) {
        return;
    }
    gMotorScopeStreamCount = 0U;
    gMotorScopeCaptureRequest = false;
    scopeCaptureCancel();
}

/**
* @brief  : Start a new stream window on the next beat.
* @param  : None
* @return : None
* @note   : Main loop with IRQs masked, e.g. when a new offset makes old sums stale.
**/
void motorScopeRestartStream(void) {
    gMotorScopeStreamCount = 0U;
}

/**
* @brief  : Let JEOS trigger a manual capture once the full history is available.
* @param  : None
* @return : MOTORSCOPE_OK, MOTORSCOPE_ERR_OFF or MOTORSCOPE_ERR_BUSY.
* @note   : Main loop, with the ADC running.
**/
int8_t motorScopeRequestCapture(void) {
    uint32_t lPrimask;
    int8_t lRet = MOTORSCOPE_ERR_BUSY;

    motorScopeArm();
    if (!gMotorScopeReady) {
        return MOTORSCOPE_ERR_OFF;
    }
    lPrimask = __get_PRIMASK();
    __disable_irq();
    if (!gMotorScopeCaptureRequest && (scopeCaptureGetState() == eSCOPE_CAPTURE_ARMED)) {
        gMotorScopeCaptureRequest = true;
        lRet = MOTORSCOPE_OK;
    }
    __set_PRIMASK(lPrimask);
    return lRet;
}

/**
* @brief  : Stream the raw AS5600 angle, its age and VBUS instead of ia, ib and theta, or go back.
* @param  : enable True for MOTORSCOPE_RAW_NAMES, false for MOTORSCOPE_NAMES.
* @return : MOTORSCOPE_OK or MOTORSCOPE_ERR_OFF.
* @note   : Main loop, with the ADC stopped: scopeConfig() must not run while JEOS
*           queues frames. Sends the frames still queued first, they belong to the old names.
**/
int8_t motorScopeSetRawAngle(bool enable) {
    const uint32_t lPeriodUs = MOTORSCOPE_HZ_PER_MHZ / BSPPWM_PERIOD_HZ;

    if (!gMotorScopeReady) {
        return MOTORSCOPE_ERR_OFF;
    }
    scopeRun(bspTickGetMs());
    if (scopeConfig(enable ? MOTORSCOPE_RAW_NAMES : MOTORSCOPE_NAMES, MOTORSCOPE_CHANNELS, lPeriodUs * MOTORSCOPE_STREAM_DECIMATION) != SCOPE_OK) {
        return MOTORSCOPE_ERR_OFF;
    }
    gMotorScopeRawAngle = enable;
    return MOTORSCOPE_OK;
}

/**
* @brief  : Average the channels over one window and queue one frame per window.
* @param  : values This beat, MOTORSCOPE_CHANNELS values.
* @param  : now DWT cycles at interrupt entry.
* @return : None
* @note   : JEOS only. Count zero overwrites old sums (restart or recalibration).
**/
static inline void motorScopeStream(const float *values, uint32_t now) {
    uint32_t lCount = gMotorScopeStreamCount;
    uint32_t lChannel;

    if (lCount == 0U) {
        memcpy(gMotorScopeStreamSum, values, sizeof(gMotorScopeStreamSum));
    } else {
        for (lChannel = 0U; lChannel < MOTORSCOPE_CHANNELS; lChannel++) {
            gMotorScopeStreamSum[lChannel] += values[lChannel];
        }
    }
    lCount++;
    if (lCount == MOTORSCOPE_STREAM_DECIMATION) {
        float lFrame[MOTORSCOPE_CHANNELS];

        for (lChannel = 0U; lChannel < MOTORSCOPE_CHANNELS; lChannel++) {
            lFrame[lChannel] = gMotorScopeStreamSum[lChannel] * (1.0f / MOTORSCOPE_STREAM_DECIMATION);
        }
        /* Angles: latest value, no mean across a 2*pi wrap */
        lFrame[MOTORSCOPE_CH_THETA_E] = values[MOTORSCOPE_CH_THETA_E];
        if (gMotorScopeRawAngle) {
            stAs5600Sample lAngle;
            const bool lOnline = (as5600GetSample(&lAngle) == AS5600_OK);

            /* One read as it is: a mean across 4095 -> 0 would point to the far side */
            lFrame[MOTORSCOPE_CH_RAW] = lOnline ? (float)lAngle.raw : MOTORSCOPE_RAW_OFFLINE;
            lFrame[MOTORSCOPE_CH_AGE] = lOnline ? ((float)(now - lAngle.cycles) * gMotorScopeUsPerCycle) : 0.0f;
        } else {
            lFrame[MOTORSCOPE_CH_THETA] = values[MOTORSCOPE_CH_THETA];
        }
        (void)scopeQueuePush(lFrame);   /* The scope counts queue overflows. */
        lCount = 0U;
    }
    gMotorScopeStreamCount = lCount;
}

/**
* @brief  : Feed this sample to the capture and the stream.
* @param  : sample This JEOS sample.
* @param  : now DWT cycles at interrupt entry.
* @return : None
* @note   : JEOS only, every beat, after the state machine (a trip triggers first,
*           so its own beat is the first sample after the trigger).
**/
void motorScopeSample(const stMotorCtrlSample *sample, uint32_t now) {
    if (sample == NULL) {
        return;
    }
    float lValues[MOTORSCOPE_CHANNELS] = {
        [MOTORSCOPE_CH_IA] = sample->current.a,
        [MOTORSCOPE_CH_IB] = sample->current.b,
        [MOTORSCOPE_CH_THETA] = sample->theta,
        [MOTORSCOPE_CH_THETA_E] = sample->thetaE,
        [MOTORSCOPE_CH_ID] = sample->currentDq.d,
        [MOTORSCOPE_CH_IQ] = sample->currentDq.q,
        [MOTORSCOPE_CH_UD] = sample->ud,
        [MOTORSCOPE_CH_UQ] = sample->uq,
    };

    if (FOCDEBUG_FAST_LOOP_ENABLE != 0U) {
        return;
    }
    if (gMotorScopeCaptureRequest && (scopeCaptureIsReady() != 0U)) {
        (void)scopeCaptureTrigger();
        gMotorScopeCaptureRequest = false;
    }
    scopeCaptureSample(lValues);
    if (gMotorScopeRawAngle) {
        lValues[MOTORSCOPE_CH_VBUS] = sample->vbus;
    }
    motorScopeStream(lValues, now);
}

/**
* @brief  : Trigger the capture on a trip, whether or not the history is full.
* @param  : None
* @return : SCOPE_OK or the scope error, kept in the fault record.
* @note   : JEOS only.
**/
int8_t motorScopeTriggerNow(void) {
    gMotorScopeCaptureRequest = false;
    return (FOCDEBUG_FAST_LOOP_ENABLE == 0U) ? scopeCaptureTriggerNow() : SCOPE_ERR_NOT_READY;
}

/**************************End of file********************************/
