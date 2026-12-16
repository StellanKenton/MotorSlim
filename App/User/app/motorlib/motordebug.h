/************************************************************************************
* @file     : motordebug.h
* @brief    : "motor" console command for bring-up of the motor drive.
* @details  : S1 step 2: initializes the TIM1 PWM (outputs off) and lets the
*             console switch MOE and set fixed duties, so the six driver inputs
*             can be checked on the scope with no motor and no bus voltage.
*             Later S1 steps add their sub-commands here.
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

/* "motor pwm on" test pattern, percent of the PWM period (S1 step 2) */
#define MOTORDEBUG_TEST_DUTY_A          50U
#define MOTORDEBUG_TEST_DUTY_B          25U
#define MOTORDEBUG_TEST_DUTY_C          75U
#define MOTORDEBUG_PERCENT              100U
#define MOTORDEBUG_PHASES               3U
#define MOTORDEBUG_DECIMAL_BASE         10
#define MOTORDEBUG_PWM_PREFIX           "pwm "
#define MOTORDEBUG_PWM_PREFIX_LEN       4U      /* strlen(MOTORDEBUG_PWM_PREFIX) */

int8_t motorDebugInit(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTORDEBUG_H */
/**************************End of file********************************/
