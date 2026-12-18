/************************************************************************************
* @file     : bsppwm.h
* @brief    : TIM1 three-phase complementary PWM for the FD6288T gate driver.
* @details  : 20 kHz center-aligned PWM on CH1-3 (PA8/PA9/PA10 -> HIN1-3) and
*             CH1N-3N (PB13/PB14/PB15 -> LIN1-3) with hardware dead time. The
*             counter runs from bspPwmInit() on; the pins carry the idle level
*             (all six low, every FET off) until bspPwmOutputEnable() sets MOE.
*             CH4 (no pin) makes the ADC trigger: PWM mode 2 with CCR4 = ARR - 1,
*             OC4REF rises one count before the peak and goes out on TRGO2.
* @author   : Stellan
* @date     : 2026-12-15
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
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
 * 34 -> 200 ns. Chosen 2026-12-15 after the scope confirmed that the FD6288T dead
 * time adds to DT_tim (HO-LO gap moved 150 ns when DT_tim moved 147 ns). Lower bound
 * with datasheet worst case: T_off estimate 210 + MT 30 - driver DT min 110 - td(on)
 * 7.7 = 122 ns; + 20 ns for -40 degC (driver DT about 90) + 50 ns margin for the
 * unmeasured T_off -> 192, rounded to 200. Tolerates T_off up to 288 ns. Revisit after
 * measuring the real T_off under load.
 */
#define BSPPWM_DTG                      34U
#define BSPPWM_DEAD_TIME_NS             200U

/* ADC trigger: OC4REF (PWM mode 2) rises when the counter reaches CCR4 counting up,
   5.9 ns before the peak; TRGO2 = OC4REF, the ADC starts on its rising edge */
#define BSPPWM_ADC_TRIGGER_COMPARE      (BSPPWM_ARR - 1U)

#define BSPPWM_PHASE_COUNT              3U
#define BSPPWM_PERCENT                  100U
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
void bspPwmGetDutyPercent(uint32_t duty[BSPPWM_PHASE_COUNT]);
void bspPwmOutputEnable(void);
void bspPwmOutputDisable(void);
uint8_t bspPwmIsOutputEnabled(void);

#ifdef __cplusplus
}
#endif

#endif /* BSPPWM_H */
/**************************End of file********************************/
