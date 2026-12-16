/************************************************************************************
* @file     : bspfasttick.h
* @brief    : Fast periodic interrupt on TIM6 (20 kHz by default).
* @details  : Stands in for the TIM1-triggered ADC interrupt of the current loop
*             until that exists (FOC stage S1), so that the data path to the host
*             (1 kHz stream and 20 kHz capture) can be built and measured now.
*             The handler runs at the same priority the current loop will use and
*             must never call RTT (RTT locks with BASEPRI at priority 2).
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef BSPFASTTICK_H
#define BSPFASTTICK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BSPFASTTICK_OK                  1
#define BSPFASTTICK_ERR_PARAM           (-1)

#define BSPFASTTICK_IRQ_PRIORITY        1U      /* Same as the future ADC interrupt: above the RTT lock */
#define BSPFASTTICK_APB_TIMER_MUL       2U      /* Timer clock = 2 x PCLK1 when APB1 is divided */
#define BSPFASTTICK_ARR_MAX             0xFFFFU
#define BSPFASTTICK_NS_PER_S            1000000000ULL

/* Called from the TIM6 interrupt, once per period */
typedef void (*pfBspFastTickHandler)(void);

int8_t bspFastTickInit(uint32_t rateHz, pfBspFastTickHandler handler);
void bspFastTickStart(void);
void bspFastTickStop(void);
uint32_t bspFastTickGetPeriodNs(void);
void TIM6_DAC_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* BSPFASTTICK_H */
/**************************End of file********************************/
