/************************************************************************************
* @file     : motorangle.c
* @brief    : Rotor electrical angle and speed of every beat.
* @details  : See motorangle.h. The sensor task publishes the speed about every millisecond,
*             JEOS reads the latest angle itself.
* @author   : Stellan
* @date     : 2026-12-30
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "motorangle.h"

#include "stm32g4xx.h"

#include "bsptick.h"
#include "sensortask.h"

static volatile float gMotorAngleOmegaE;        /* Single aligned word, sensor task writes, JEOS reads */
static float gMotorAngleSecondsPerCycle;        /* Set once at init, like the next one */
static uint32_t gMotorAngleMaxAgeCycles;

/**
* @brief  : Set up the time scales.
* @param  : None
* @return : None
* @note   : Main loop, once, before the ADC is armed.
**/
void motorAngleInit(void) {
    gMotorAngleSecondsPerCycle = 1.0f / (float)SystemCoreClock;
    gMotorAngleMaxAgeCycles = (SystemCoreClock / MOTORCTRL_US_PER_S) * MOTORCTRL_ENCODER_MAX_AGE_US;
}

/**
* @brief  : Publish signed electrical speed from the mechanical speed estimate.
* @param  : None
* @return : None
* @note   : Main loop only. JEOS checks the latest completed read independently.
**/
void motorAngleUpdateSpeed(void) {
    const float lScale = (float)(MOTORCTRL_ENCODER_DIR * MOTORCTRL_POLE_PAIRS) * MOTORCTRL_RAD_S_PER_RPM;
    stSensorMotion lMotion;

    sensorGetMotion(&lMotion);
    gMotorAngleOmegaE = (lMotion.valid && ((bspTickGetCycles() - lMotion.cycles) <= gMotorAngleMaxAgeCycles))
                      ? lMotion.rpm * lScale : 0.0f;
}

/**
* @brief  : Get a recent AS5600 sample without starting a bus transaction.
* @param  : angle Destination for the latest completed read.
* @return : False while offline or if updates have stalled.
* @note   : Main loop or JEOS. The DWT subtraction also works across a wrap.
**/
bool motorAngleRead(stAs5600Sample *angle) {
    return (as5600GetSample(angle) == AS5600_OK) &&
           ((bspTickGetCycles() - angle->cycles) < gMotorAngleMaxAgeCycles);
}

/**
* @brief  : Tell whether a mode that needs the rotor angle may start.
* @param  : None
* @return : False while the AS5600 is offline or stale.
* @note   : Main loop or JEOS.
**/
bool motorAngleIsFresh(void) {
    stAs5600Sample lAngle;

    return motorAngleRead(&lAngle);
}

/**
* @brief  : Estimate rotor electrical angle at JEOS entry for this PWM period.
* @param  : sample Feedback fields to fill, independent of the open-loop command.
* @param  : now DWT cycles at interrupt entry.
* @return : None
* @note   : JEOS only. The read timestamp already includes bus time in the age.
**/
void motorAngleEstimate(stMotorCtrlSample *sample, uint32_t now) {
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
    if (lAge > gMotorAngleMaxAgeCycles) {
        return;
    }
    sample->omegaE = gMotorAngleOmegaE;

    /* Reduce the signed electrical phase modulo one encoder turn before scaling. */
    lPhase = (uint32_t)(MOTORCTRL_ENCODER_DIR * MOTORCTRL_POLE_PAIRS * (int32_t)lAngle.raw) & AS5600_ANGLE_MASK;
    lTheta = (float)lPhase * (MOTORCTRL_TWO_PI / (float)AS5600_COUNTS_PER_REV) - MOTORCTRL_ELEC_ZERO_RAD
             + sample->omegaE * ((float)lAge * gMotorAngleSecondsPerCycle + MOTORCTRL_FILTER_DELAY_S);

    /* Remove whole turns in constant time, including reverse rotation. */
    lTheta -= (float)(int32_t)(lTheta / MOTORCTRL_TWO_PI) * MOTORCTRL_TWO_PI;
    if (lTheta < 0.0f) {
        lTheta += MOTORCTRL_TWO_PI;
    }
    sample->thetaE = (lTheta < MOTORCTRL_TWO_PI) ? lTheta : 0.0f;
    sample->thetaEValid = true;
}

/**************************End of file********************************/
