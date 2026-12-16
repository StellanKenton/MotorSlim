/************************************************************************************
* @file     : bspfasttick.c
* @brief    : Fast periodic interrupt on TIM6 (20 kHz by default).
* @details  : TIM6 counts up from the APB1 timer clock without prescaler; the
*             update interrupt calls the registered handler. Re-run
*             bspFastTickInit() after a core clock change.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "bspfasttick.h"

#include <stddef.h>

#include "stm32g4xx.h"
#include "stm32g4xx_ll_bus.h"
#include "stm32g4xx_ll_rcc.h"
#include "stm32g4xx_ll_tim.h"

static pfBspFastTickHandler gBspFastTickHandler = NULL;
static uint32_t gBspFastTickPeriodNs = 0U;

/**
* @brief  : TIM6 input clock in Hz.
* @param  : None
* @return : APB1 timer clock.
**/
static uint32_t bspFastTickTimerClockHz(void) {
    uint32_t lPrescaler = LL_RCC_GetAPB1Prescaler();
    uint32_t lPclk1 = __LL_RCC_CALC_PCLK1_FREQ(SystemCoreClock, lPrescaler);

    return (lPrescaler == LL_RCC_APB1_DIV_1) ? lPclk1 : (lPclk1 * BSPFASTTICK_APB_TIMER_MUL);
}

/**
* @brief  : Configure TIM6 for rateHz and register the handler; does not start it.
* @param  : rateHz  Interrupt rate in Hz.
* @param  : handler Function called from the interrupt.
* @return : BSPFASTTICK_OK, or BSPFASTTICK_ERR_PARAM if the handler is missing or
*             the rate cannot be reached without prescaler.
* @note   : Main-loop context, with the timer stopped. The real period is
*             timer clock / round(timer clock / rateHz), see bspFastTickGetPeriodNs().
**/
int8_t bspFastTickInit(uint32_t rateHz, pfBspFastTickHandler handler) {
    uint32_t lClockHz = bspFastTickTimerClockHz();
    uint32_t lTicks;

    if ((handler == NULL) || (rateHz == 0U) || (rateHz > lClockHz)) {
        return BSPFASTTICK_ERR_PARAM;
    }
    lTicks = (lClockHz + (rateHz / 2U)) / rateHz;
    if ((lTicks < 2U) || ((lTicks - 1U) > BSPFASTTICK_ARR_MAX)) {
        return BSPFASTTICK_ERR_PARAM;
    }

    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM6);
    LL_TIM_DisableCounter(TIM6);
    LL_TIM_SetPrescaler(TIM6, 0U);
    LL_TIM_SetAutoReload(TIM6, lTicks - 1U);
    LL_TIM_GenerateEvent_UPDATE(TIM6);
    LL_TIM_ClearFlag_UPDATE(TIM6);
    LL_TIM_EnableIT_UPDATE(TIM6);

    gBspFastTickHandler = handler;
    gBspFastTickPeriodNs = (uint32_t)(((uint64_t)lTicks * BSPFASTTICK_NS_PER_S) / lClockHz);
    NVIC_SetPriority(TIM6_DAC_IRQn, BSPFASTTICK_IRQ_PRIORITY);
    NVIC_EnableIRQ(TIM6_DAC_IRQn);
    return BSPFASTTICK_OK;
}

/**
* @brief  : Start the periodic interrupt.
* @param  : None
* @return : None
* @note   : Main-loop context, after bspFastTickInit().
**/
void bspFastTickStart(void) {
    LL_TIM_SetCounter(TIM6, 0U);
    LL_TIM_EnableCounter(TIM6);
}

/**
* @brief  : Stop the periodic interrupt; a pending one may still run once.
* @param  : None
* @return : None
* @note   : Main-loop context.
**/
void bspFastTickStop(void) {
    LL_TIM_DisableCounter(TIM6);
}

/**
* @brief  : Real period of the interrupt.
* @param  : None
* @return : Period in ns, 0 before bspFastTickInit().
* @note   : Any context.
**/
uint32_t bspFastTickGetPeriodNs(void) {
    return gBspFastTickPeriodNs;
}

/**
* @brief  : TIM6 update interrupt (shared vector with the DAC underrun, unused).
* @param  : None
* @return : None
**/
void TIM6_DAC_IRQHandler(void) {
    if (LL_TIM_IsActiveFlag_UPDATE(TIM6) != 0U) {
        /* Clear first: the write needs a few cycles to reach the peripheral */
        LL_TIM_ClearFlag_UPDATE(TIM6);
        if (gBspFastTickHandler != NULL) {
            gBspFastTickHandler();
        }
    }
}

/**************************End of file********************************/
