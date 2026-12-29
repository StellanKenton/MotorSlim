/************************************************************************************
* @file     : motorprotect.h
* @brief    : Software protection limits of the motor drive.
* @details  : Over-current, bus-voltage and overspeed checks on one JEOS sample,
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
/* Electrical speed. At 100 Hz the M1 rotor holds 15 mJ, about what C31 + C70 (200 uF)
   take from 12 V to the overvoltage limit. The speed lags by 2 ms, so the real
   speed at the trip is higher: 106 to 109 Hz for a free M1 at 100 mA (measured). */
#define MOTORPROTECT_OVERSPEED_HZ     100.0f
#define MOTORPROTECT_OVERSPEED_RAD_S  (MOTORPROTECT_OVERSPEED_HZ * MOTORCTRL_TWO_PI)
#define MOTORPROTECT_OVERSPEED_TICKS  60U       /* 3 ms: three speed updates, one bad angle read must not trip */

#ifdef __cplusplus
extern "C" {
#endif

/* Main loop, before arming the ADC: the next JEOS restarts the voltage streaks. */
void motorProtectNewSession(void);
/* JEOS only. */
uint32_t motorProtectLimits(const stMotorCtrlSample *sample);
uint32_t motorProtectQualify(uint32_t limits, bool outputOn);   /* UV and overspeed only while MOE is on */
void motorProtectReset(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTORPROTECT_H */
/**************************End of file********************************/
