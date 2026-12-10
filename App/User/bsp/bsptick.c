/************************************************************************************
* @file     : bsptick.c
* @brief    : 1 ms system tick on SysTick.
* @details  : SysTick runs from HCLK, so bspTickInit() must be called again after
*             every core clock change. The ms counter keeps counting across re-inits.
* @author   : Stellan
* @date     : 2026-12-10
* @version  :
* @copyright: Copyright (c) 2026 ResMed. All rights reserved.
***********************************************************************************/
#include "bsptick.h"

#include "stm32g4xx.h"

static volatile uint32_t gBspTickMs = 0U;

/**
* @brief  : Start or re-arm SysTick at 1 kHz.
* @param  : coreClockHz Current HCLK in Hz.
* @return : BSPTICK_OK on success, BSPTICK_ERR_PARAM if the reload does not fit.
* @note   : Main-loop context only.
**/
int8_t bspTickInit(uint32_t coreClockHz) {
    if (coreClockHz < BSPTICK_RATE_HZ) {
        return BSPTICK_ERR_PARAM;
    }
    if (SysTick_Config(coreClockHz / BSPTICK_RATE_HZ) != 0U) {
        return BSPTICK_ERR_PARAM;
    }
    NVIC_SetPriority(SysTick_IRQn, BSPTICK_IRQ_PRIORITY);
    return BSPTICK_OK;
}

/**
* @brief  : Milliseconds since boot, wraps after about 49.7 days.
* @param  : None
* @return : Tick count in ms.
* @note   : Task and ISR context. Compare with (uint32_t)(now - start) >= timeoutMs.
**/
uint32_t bspTickGetMs(void) {
    return gBspTickMs;
}

/**
* @brief  : SysTick interrupt, advances the ms counter.
* @param  : None
* @return : None
**/
void SysTick_Handler(void) {
    gBspTickMs++;
}

/**************************End of file********************************/
