/************************************************************************************
* @file     : bspclock.c
* @brief    : Power and clock tree setup.
* @details  : Switches from the reset clock (HSI 16 MHz) to PLL on HSE at 170 MHz.
*             On failure the core keeps running on HSI and an error code is returned.
*             Every wait uses the SysTick ms counter, so bspTickInit() must run first.
* @author   : Stellan
* @date     : 2026-12-10
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "bspclock.h"

#include "stm32g4xx.h"
#include "stm32g4xx_ll_bus.h"
#include "stm32g4xx_ll_pwr.h"
#include "stm32g4xx_ll_rcc.h"
#include "stm32g4xx_ll_system.h"

#include "bsptick.h"

/**
* @brief  : Poll a ready flag until it is set or the timeout expires.
* @param  : isReady   Flag reader returning non-zero when ready.
* @param  : timeoutMs Timeout in ms.
* @return : 1 when ready, 0 on timeout.
**/
static uint8_t bspClockWait(pfBspClockIsReady isReady, uint32_t timeoutMs) {
    uint32_t lStart = bspTickGetMs();

    while (isReady() == 0U) {
        if ((uint32_t)(bspTickGetMs() - lStart) >= timeoutMs) {
            return 0U;
        }
    }
    return 1U;
}

static uint32_t bspClockIsLatencySet(void) {
    return (LL_FLASH_GetLatency() == BSPCLOCK_FLASH_LATENCY) ? 1U : 0U;
}

static uint32_t bspClockIsPllSysclk(void) {
    return (LL_RCC_GetSysClkSource() == LL_RCC_SYS_CLKSOURCE_STATUS_PLL) ? 1U : 0U;
}

/**
* @brief  : Configure power, flash and clocks for 170 MHz operation.
* @param  : None
* @return : BSPCLOCK_OK on success, negative BSPCLOCK_ERR_* on failure.
* @note   : Main-loop context, once at boot. Updates SystemCoreClock; the caller
*           must re-arm SysTick with bspTickInit(SystemCoreClock) afterwards.
**/
int8_t bspClockInit(void) {
    volatile uint32_t lLoop;

    LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_SYSCFG);
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_PWR);

    /* After reset PB4/PB6 carry the UCPD dead-battery pull-downs; release them
       so the pins can be used as SPI1_MISO and TIM4_CH1. */
    LL_PWR_DisableUCPDDeadBattery();

    /* Raise flash wait states before raising the clock */
    LL_FLASH_SetLatency(BSPCLOCK_FLASH_LATENCY);
    if (bspClockWait(bspClockIsLatencySet, BSPCLOCK_LATENCY_TIMEOUT_MS) == 0U) {
        return BSPCLOCK_ERR_LATENCY;
    }
    LL_FLASH_EnablePrefetch();
    LL_FLASH_EnableInstCache();
    LL_FLASH_EnableDataCache();

    LL_PWR_EnableRange1BoostMode();

    LL_RCC_HSE_Enable();
    if (bspClockWait(LL_RCC_HSE_IsReady, BSPCLOCK_HSE_TIMEOUT_MS) == 0U) {
        LL_RCC_HSE_Disable();
        return BSPCLOCK_ERR_HSE;
    }

    LL_RCC_PLL_ConfigDomain_SYS(LL_RCC_PLLSOURCE_HSE, BSPCLOCK_PLLM, BSPCLOCK_PLLN, BSPCLOCK_PLLR);
    LL_RCC_PLL_EnableDomain_SYS();
    LL_RCC_PLL_Enable();
    if (bspClockWait(LL_RCC_PLL_IsReady, BSPCLOCK_PLL_TIMEOUT_MS) == 0U) {
        LL_RCC_PLL_Disable();
        return BSPCLOCK_ERR_PLL;
    }

    /* Above 150 MHz the switch must pass through HCLK = SYSCLK/2 for >= 1 us (RM0440 6.1.5) */
    LL_RCC_SetAHBPrescaler(LL_RCC_SYSCLK_DIV_2);
    LL_RCC_SetSysClkSource(LL_RCC_SYS_CLKSOURCE_PLL);
    if (bspClockWait(bspClockIsPllSysclk, BSPCLOCK_SWITCH_TIMEOUT_MS) == 0U) {
        LL_RCC_SetAHBPrescaler(LL_RCC_SYSCLK_DIV_1);
        return BSPCLOCK_ERR_SWITCH;
    }
    for (lLoop = 0U; lLoop < BSPCLOCK_AHB_STEP_LOOPS; lLoop++) {
    }
    LL_RCC_SetAHBPrescaler(LL_RCC_SYSCLK_DIV_1);
    LL_RCC_SetAPB1Prescaler(LL_RCC_APB1_DIV_1);
    LL_RCC_SetAPB2Prescaler(LL_RCC_APB2_DIV_1);

    SystemCoreClockUpdate();
    return BSPCLOCK_OK;
}

/**************************End of file********************************/
