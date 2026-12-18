/************************************************************************************
* @file     : motorprotect.h
* @brief    : Software protection limits of the motor drive.
* @details  : Instantaneous over-current and bus-voltage checks on one JEOS sample,
*             and the debounce that turns them into trip bits (MOTORCTRL_FAULT_*).
* @author   : Stellan
* @date     : 2026-12-18
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef MOTORPROTECT_H
#define MOTORPROTECT_H

#include <stdbool.h>
#include <stdint.h>

#include "motorctrl.h"

#define MOTORPROTECT_OC_A             1.8f      /* Any phase, trips on one sample */
#define MOTORPROTECT_UV_V             11.5f     /* Running floor 11.0 V + margin, hardware.md 5 */
#define MOTORPROTECT_OV_V             17.0f
#define MOTORPROTECT_VBUS_TICKS       20U       /* 1 ms continuously outside one limit */

#ifdef __cplusplus
extern "C" {
#endif

/* Main loop, before arming the ADC: the next JEOS restarts the voltage streaks. */
void motorProtectNewSession(void);
/* JEOS only. */
uint32_t motorProtectLimits(const stMotorCtrlSample *sample);
uint32_t motorProtectQualify(uint32_t limits, bool outputOn);   /* UV only while MOE is on */
void motorProtectReset(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTORPROTECT_H */
/**************************End of file********************************/
