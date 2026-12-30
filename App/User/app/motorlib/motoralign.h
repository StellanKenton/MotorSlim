/************************************************************************************
* @file     : motoralign.h
* @brief    : ALIGN: check of the electrical zero.
* @details  : Pulls the rotor to +90 and then to 0 electrical degrees, and works out from the
*             AS5600 where the zero is. The zero in use is the constant
*             MOTORCTRL_ELEC_ZERO_MDEG; this only measures and compares.
* @author   : Stellan
* @date     : 2026-12-30
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef MOTORALIGN_H
#define MOTORALIGN_H

#include <stdbool.h>
#include <stdint.h>

#include "motorctrl.h"

#define MOTORALIGN_PENDING            0         /* Window not settled yet */

/* The angle window of one run. */
typedef struct {
    uint32_t ticks;         /* Completed PWM writes, across both holds */
    uint16_t startRaw;      /* Angle at the end of the +90 degree hold */
    uint32_t sinceCycles;   /* DWT at the start of collection */
    uint32_t sequence;      /* Last AS5600 sequence consumed */
    uint32_t next;          /* Next entry of raw to overwrite */
    uint32_t count;         /* Consecutive samples in raw */
    uint16_t raw[MOTORCTRL_ALIGN_WINDOW];
} stMotorAlign;

/* JEOS fills the result, then advances count. */
typedef struct {
    uint32_t count;         /* Finished attempts */
    int8_t result;          /* MOTORCTRL_OK or MOTORCTRL_ERR_* of the last one */
    int32_t move;           /* Counts moved from +90 to 0 degrees, positive = with the vector */
    float zero;             /* Zero measured by the last good attempt, rad in [0, 2*pi) */
    bool valid;             /* At least one good attempt since boot */
} stMotorAlignResult;

#ifdef __cplusplus
extern "C" {
#endif

/* Main loop only. */
void motorAlignGetResult(stMotorAlignResult *result);
/* JEOS only. The uint32_t functions return MOTORCTRL_BEAT_*, or fault bits. */
void motorAlignStart(void);
uint32_t motorAlignPrepare(stMotorCtrlSample *sample);
uint32_t motorAlignRun(stMotorCtrlSample *sample);

#ifdef __cplusplus
}
#endif

#endif /* MOTORALIGN_H */
/**************************End of file********************************/
