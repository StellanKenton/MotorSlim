/************************************************************************************
* @file     : motorprotect.c
* @brief    : Software protection limits of the motor drive.
* @details  : Over-current passes through on the first sample; under- and
*             over-voltage need MOTORPROTECT_VBUS_TICKS consecutive samples.
*             Ownership: JEOS alone writes the streak counters, including their
*             reset. The main loop only bumps the session sequence before it arms
*             the ADC, and JEOS restarts the streaks when it sees a new value.
* @author   : Stellan
* @date     : 2026-12-18
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "motorprotect.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>

static volatile uint32_t gMotorProtectSessionSeq;   /* Main writes */
static uint32_t gMotorProtectSeenSessionSeq;        /* JEOS only */
static uint32_t gMotorProtectUvTicks;               /* JEOS only */
static uint32_t gMotorProtectOvTicks;               /* JEOS only */
static uint32_t gMotorProtectSpeedTicks;            /* JEOS only */

/**
* @brief  : Mark a new sampling session.
* @param  : None
* @return : None
* @note   : Main loop, with the ADC stopped.
**/
void motorProtectNewSession(void) {
    gMotorProtectSessionSeq++;
}

/**
* @brief  : Check the instantaneous limits, also used to judge a clear request.
* @param  : sample This JEOS sample.
* @return : All violations on this sample, MOTORCTRL_FAULT_* bits; MOTORCTRL_FAULT_STATE
*           for a NULL sample, so a bad call trips instead of passing.
* @note   : JEOS only. Phase currents count only once an offset is published. The speed
*           is zero while the encoder is offline or stale, so overspeed cannot see a
*           lost sensor: modes that use the rotor angle trip with
*           MOTORCTRL_FAULT_ENCODER instead.
**/
uint32_t motorProtectLimits(const stMotorCtrlSample *sample) {
    uint32_t lMask = 0U;

    if (sample == NULL) {
        return MOTORCTRL_FAULT_STATE;
    }

    if (sample->currentValid) {
        if (fabsf(sample->current.a) > MOTORPROTECT_OC_A) {
            lMask |= MOTORCTRL_FAULT_OC_U;
        }
        if (fabsf(sample->current.b) > MOTORPROTECT_OC_A) {
            lMask |= MOTORCTRL_FAULT_OC_V;
        }
        if (fabsf(sample->current.c) > MOTORPROTECT_OC_A) {
            lMask |= MOTORCTRL_FAULT_OC_W;
        }
    }
    if (sample->vbus < MOTORPROTECT_UV_V) {
        lMask |= MOTORCTRL_FAULT_UV;
    } else if (sample->vbus > MOTORPROTECT_OV_V) {
        lMask |= MOTORCTRL_FAULT_OV;
    }
    if (fabsf(sample->omegaE) > MOTORPROTECT_OVERSPEED_RAD_S) {
        lMask |= MOTORCTRL_FAULT_OVERSPEED;
    }
    return lMask;
}

/**
* @brief  : Extend or break one streak.
* @param  : ticks Streak length of this limit.
* @param  : violated True when this sample is outside the limit.
* @param  : needed Streak length that trips, in beats.
* @return : True once the streak reaches the needed length.
**/
static inline bool motorProtectDebounce(uint32_t *ticks, bool violated, uint32_t needed) {
    *ticks = violated ? *ticks + 1U : 0U;
    return *ticks >= needed;
}

/**
* @brief  : Turn this beat's violations into trip bits.
* @param  : limits Result of motorProtectLimits() for this beat.
* @param  : outputOn True in CHARGE and RUN (MOE on). Undervoltage only counts then:
*           with MOE off nothing is driven, so a low bus has nothing to protect,
*           and "motor offset" must still work below the running floor. Overspeed
*           only counts then too: tripping turns the outputs off, and a rotor that
*           coasts or is turned by hand in IDLE is not a fault.
* @return : Trip bits; zero when the drive may keep running.
* @note   : JEOS only, every beat outside FAULT. The first sample of a new session
*           counts as beat one. Overcurrent and overvoltage count in every state
*           (a coasting motor can pump the bus through the body diodes). No state
*           changes or output writes here.
**/
uint32_t motorProtectQualify(uint32_t limits, bool outputOn) {
    uint32_t lTrip = limits & (MOTORCTRL_FAULT_OC_MASK | MOTORCTRL_FAULT_STATE);   /* No debounce */

    if (gMotorProtectSeenSessionSeq != gMotorProtectSessionSeq) {
        gMotorProtectSeenSessionSeq = gMotorProtectSessionSeq;
        motorProtectReset();
    }
    if (motorProtectDebounce(&gMotorProtectUvTicks, outputOn && ((limits & MOTORCTRL_FAULT_UV) != 0U), MOTORPROTECT_VBUS_TICKS)) {
        lTrip |= MOTORCTRL_FAULT_UV;
    }
    if (motorProtectDebounce(&gMotorProtectOvTicks, (limits & MOTORCTRL_FAULT_OV) != 0U, MOTORPROTECT_VBUS_TICKS)) {
        lTrip |= MOTORCTRL_FAULT_OV;
    }
    if (motorProtectDebounce(&gMotorProtectSpeedTicks, outputOn && ((limits & MOTORCTRL_FAULT_OVERSPEED) != 0U), MOTORPROTECT_OVERSPEED_TICKS)) {
        lTrip |= MOTORCTRL_FAULT_OVERSPEED;
    }
    return lTrip;
}

/**
* @brief  : Drop every streak at a session boundary or a trip.
* @param  : None
* @return : None
* @note   : JEOS only.
**/
void motorProtectReset(void) {
    gMotorProtectUvTicks = 0U;
    gMotorProtectOvTicks = 0U;
    gMotorProtectSpeedTicks = 0U;
}

/**************************End of file********************************/
