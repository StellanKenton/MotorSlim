/************************************************************************************
* @file     : bsptick.c
* @brief    : 1 ms system tick on SysTick and DWT cycle counter.
* @details  : SysTick runs from HCLK, so bspTickInit() must be called again after
*             every core clock change. The ms counter keeps counting across re-inits.
*             The DWT cycle counter wraps every 2^32 cycles (about 25 s at 170 MHz):
*             only use it for differences shorter than that.
* @author   : Stellan
* @date     : 2026-12-10
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "bsptick.h"

#include "stm32g4xx.h"

static volatile uint32_t gBspTickMs = 0U;
static uint32_t gBspTickCoreClockHz = 0U;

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

    gBspTickCoreClockHz = coreClockHz;
    /* The cycle counter needs the trace block enabled; harmless to repeat on re-init */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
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
* @brief  : Free-running core cycle counter.
* @param  : None
* @return : DWT CYCCNT.
* @note   : Task and ISR context. Use (uint32_t)(end - start) for durations.
**/
uint32_t bspTickGetCycles(void) {
    return DWT->CYCCNT;
}

/**
* @brief  : Convert a cycle count to microseconds at the current core clock.
* @param  : cycles Duration in core cycles.
* @return : Duration in us, 0 before bspTickInit().
* @note   : Task and ISR context.
**/
uint32_t bspTickCyclesToUs(uint32_t cycles) {
    uint32_t lCyclesPerUs = gBspTickCoreClockHz / BSPTICK_US_PER_S;

    if (lCyclesPerUs == 0U) {
        return 0U;
    }
    return cycles / lCyclesPerUs;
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
