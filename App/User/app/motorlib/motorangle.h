/************************************************************************************
* @file     : motorangle.h
* @brief    : Rotor electrical angle and speed of every beat.
* @details  : Extrapolates the last AS5600 angle to the sampling instant. Everything that knows
*             about the sensor on the electrical side is here: direction, pole pairs, zero,
*             age limit and filter delay.
* @author   : Stellan
* @date     : 2026-12-30
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef MOTORANGLE_H
#define MOTORANGLE_H

#include <stdbool.h>
#include <stdint.h>

#include "as5600.h"
#include "motorctrl.h"


#ifdef __cplusplus
extern "C" {
#endif

/* Main loop only. */
void motorAngleInit(void);
void motorAngleUpdateSpeed(void);       /* After each sensor task update */
/* Main loop or JEOS. */
bool motorAngleRead(stAs5600Sample *angle);
bool motorAngleIsFresh(void);
/* JEOS only. */
void motorAngleEstimate(stMotorCtrlSample *sample, uint32_t now);

#ifdef __cplusplus
}
#endif

#endif /* MOTORANGLE_H */
/**************************End of file********************************/
