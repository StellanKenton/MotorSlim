/************************************************************************************
* @file     : bsppwm.h
* @brief    : TIM1 three-phase complementary PWM for the FD6288T gate driver.
* @details  : 20 kHz center-aligned PWM on CH1-3 (PA8/PA9/PA10 -> HIN1-3) and
*             CH1N-3N (PB13/PB14/PB15 -> LIN1-3) with hardware dead time. The
*             counter runs from bspPwmInit() on; the pins carry the idle level
*             (all six low, every FET off) until bspPwmOutputEnable() sets MOE.
*             The ADC trigger (CH4 / TRGO2) is not configured yet (S1 step 3).
* @author   : Stellan
* @date     : 2026-12-15
* @version  :
* @copyright: Copyright (c) 2026 ResMed. All rights reserved.
***********************************************************************************/
#ifndef BSPPWM_H
#define BSPPWM_H

#include <stdint.h>

#include "stm32g4xx.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BSPPWM_OK                       1
#define BSPPWM_ERR_CLOCK                (-1)    /* Timer clock is not BSPPWM_TIMER_CLOCK_HZ */

/* TIM1 runs from PCLK2 = SYSCLK (APB2 not divided, see bspclock) */
#define BSPPWM_TIMER_CLOCK_HZ           170000000U

/* Center-aligned: one period = 2 x ARR timer clocks -> 170 MHz / 8500 = 20 kHz */
#define BSPPWM_ARR                      4250U
#define BSPPWM_PERIOD_HZ                20000U
#define BSPPWM_REPETITION               0U      /* Update event at both the peak and the valley */

/*
 * Dead time: DT = DTG x tDTS, tDTS = 1 / 170 MHz = 5.882 ns (CKD = 00, DTG[7:5] = 0xx).
 * 50 -> 294 ns. Chosen 2026-12-15 on the conservative model (driver dead time not
 * assumed to add): toff max 176 + T_off worst estimate 210 - DT min 110 - td(on) 7.7
 * = 268 ns lower bound at VCC 12 V. To be reduced once the scope has measured the
 * driver dead time and the real turn-off time.
 */
#define BSPPWM_DTG                      50U
#define BSPPWM_DEAD_TIME_NS             294U

#define BSPPWM_DUTY_MIN                 0.0f
#define BSPPWM_DUTY_MAX                 1.0f
#define BSPPWM_ROUND_HALF               0.5f

/* One TIM1 output pin; the LL GPIO setters take a single pin each */
typedef struct {
    GPIO_TypeDef *port;
    uint32_t pin;           /* LL_GPIO_PIN_x, x = 8..15 */
    uint32_t alternate;     /* LL_GPIO_AF_x */
} stBspPwmPin;

int8_t bspPwmInit(void);
void bspPwmSetDuty(float da, float db, float dc);
void bspPwmOutputEnable(void);
void bspPwmOutputDisable(void);
uint8_t bspPwmIsOutputEnabled(void);

#ifdef __cplusplus
}
#endif

#endif /* BSPPWM_H */
/**************************End of file********************************/
