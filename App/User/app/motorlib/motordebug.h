/************************************************************************************
* @file     : motordebug.h
* @brief    : "motor" console command for bring-up of the motor drive.
* @details  : Main-loop commands for protected startup, stop, fault recovery,
*             ADC sampling, offset calibration and scope capture.
* @author   : Stellan
* @date     : 2026-12-15
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef MOTORDEBUG_H
#define MOTORDEBUG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MOTORDEBUG_OK                   1

#define MOTORDEBUG_ERR_PWM              (-20)
#define MOTORDEBUG_ERR_ADC              (-21)
#define MOTORDEBUG_ERR_CONSOLE          (-22)

/* "motor hold [deg [mV]]": electrical angle in whole degrees, 0 when omitted. */
#define MOTORDEBUG_HOLD_DEG_LIMIT       360L
#define MOTORDEBUG_RAD_PER_DEG          0.0174532925f
#define MOTORDEBUG_DECIMAL_BASE         10
#define MOTORDEBUG_CUR_ARGS             3U      /* "motor cur|iq <mA1> <mA2> [Hz]" */
#define MOTORDEBUG_TORQUE_ARGS          2U      /* "motor torque <mA> [Hz]" */
#define MOTORDEBUG_SPEED_ARGS           2U      /* "motor speed <rpm> [Hz]" */
#define MOTORDEBUG_LIMIT_ARGS           2U      /* "motor limit <mA> [rpm/s]" */

int8_t motorDebugInit(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTORDEBUG_H */
/**************************End of file********************************/
