/************************************************************************************
* @file     : rotorspeed.h
* @brief    : Mechanical position and speed from a 12-bit angle (M method).
* @details  : Unwraps the angle into a multi-turn position and divides the position change over
*             a sliding window by the measured time. No chip headers, also builds on a PC.
* @author   : Stellan
* @date     : 2026-12-19
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef ROTORSPEED_H
#define ROTORSPEED_H

#include <stdint.h>


#ifdef __cplusplus
extern "C" {
#endif

#define ROTORSPEED_COUNTS_PER_REV       4096U
/* Intervals in the window. At 1 kHz: 4 ms, 1 count = 3.66 rpm, the result lags by
   half the window (2 ms). More = finer steps, but the lag limits the speed loop. */
#define ROTORSPEED_WINDOW               4U
#define ROTORSPEED_SLOTS                (ROTORSPEED_WINDOW + 1U)
#define ROTORSPEED_S_PER_MIN            60.0f

typedef struct {
    float rpmPerCountPerCycle;              /* 60 * clock / counts per rev */
    uint32_t position[ROTORSPEED_SLOTS];    /* Counts, modulo 2^32 */
    uint32_t cycles[ROTORSPEED_SLOTS];
    uint32_t head;                          /* Newest entry */
    uint32_t count;                         /* Valid entries */
    float rpm;                              /* Mechanical, sign = direction of rising angle */
} stRotorSpeed;

void rotorSpeedInit(stRotorSpeed *speed, uint32_t clockHz);
void rotorSpeedReset(stRotorSpeed *speed);
void rotorSpeedUpdate(stRotorSpeed *speed, uint16_t raw, uint32_t cycles);
int32_t rotorSpeedGetPosition(const stRotorSpeed *speed);

#ifdef __cplusplus
}
#endif

#endif /* ROTORSPEED_H */
/**************************End of file********************************/
