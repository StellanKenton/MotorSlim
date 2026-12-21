/************************************************************************************
* @file     : rotorspeed.c
* @brief    : Mechanical position and speed from a 12-bit angle (M method).
* @details  : One owner per instance, no locking inside. The rotor must turn less than half a
*             revolution between samples (30000 rpm at 1 kHz).
* @author   : Stellan
* @date     : 2026-12-19
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "rotorspeed.h"

#include <stddef.h>

/**
* @brief  : Prepare an instance.
* @param  : speed   Instance.
* @param  : clockHz Rate of the counter passed to rotorSpeedUpdate().
* @return : None
**/
void rotorSpeedInit(stRotorSpeed *speed, uint32_t clockHz) {
    if (speed == NULL) {
        return;
    }
    speed->rpmPerCountPerCycle = ROTORSPEED_S_PER_MIN * (float)clockHz / (float)ROTORSPEED_COUNTS_PER_REV;
    rotorSpeedReset(speed);
}

/**
* @brief  : Forget the history, e.g. after the sensor was offline.
* @param  : speed Instance.
* @return : None
* @note   : The position restarts from the next raw angle: the turn count is lost.
**/
void rotorSpeedReset(stRotorSpeed *speed) {
    if (speed == NULL) {
        return;
    }
    speed->head = 0U;
    speed->count = 0U;
    speed->rpm = 0.0f;
}

/**
* @brief  : Add one sample and update position and speed.
* @param  : speed  Instance.
* @param  : raw    Angle, 0 to 4095.
* @param  : cycles Time of the sample; wrapping is fine, the window is far shorter.
* @return : None
* @note   : Until the window is full the speed uses the samples there are.
**/
void rotorSpeedUpdate(stRotorSpeed *speed, uint16_t raw, uint32_t cycles) {
    uint32_t lNext;
    uint32_t lOldest;
    uint32_t lElapsed;
    int32_t lMoved;

    if (speed == NULL) {
        return;
    }
    if (speed->count == 0U) {
        speed->head = 0U;
        speed->position[0] = raw;
        speed->cycles[0] = cycles;
        speed->count = 1U;
        return;
    }

    /* Shortest way round: bring the difference into [-2048, 2048) */
    lMoved = (int32_t)((raw - speed->position[speed->head]) & (ROTORSPEED_COUNTS_PER_REV - 1U));
    if (lMoved >= (int32_t)(ROTORSPEED_COUNTS_PER_REV / 2U)) {
        lMoved -= (int32_t)ROTORSPEED_COUNTS_PER_REV;
    }
    lNext = (speed->head + 1U) % ROTORSPEED_SLOTS;
    speed->position[lNext] = speed->position[speed->head] + (uint32_t)lMoved;
    speed->cycles[lNext] = cycles;
    speed->head = lNext;
    if (speed->count < ROTORSPEED_SLOTS) {
        speed->count++;
    }

    lOldest = (lNext + ROTORSPEED_SLOTS + 1U - speed->count) % ROTORSPEED_SLOTS;
    lElapsed = cycles - speed->cycles[lOldest];
    lMoved = (int32_t)(speed->position[lNext] - speed->position[lOldest]);
    if (lElapsed != 0U) {
        speed->rpm = (float)lMoved * speed->rpmPerCountPerCycle / (float)lElapsed;
    }
}

/**
* @brief  : Multi-turn position.
* @param  : speed Instance.
* @return : Counts since the turn that held the first sample, 0 without samples.
**/
int32_t rotorSpeedGetPosition(const stRotorSpeed *speed) {
    if ((speed == NULL) || (speed->count == 0U)) {
        return 0;
    }
    return (int32_t)speed->position[speed->head];
}

/**************************End of file********************************/
