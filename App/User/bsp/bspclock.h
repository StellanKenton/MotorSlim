/************************************************************************************
* @file     : bspclock.h
* @brief    : Power and clock tree setup.
* @details  : HSE 24 MHz -> PLL -> SYSCLK 170 MHz in range 1 boost mode,
*             AHB/APB1/APB2 all at 170 MHz.
* @author   : Stellan
* @date     : 2026-12-10
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef BSPCLOCK_H
#define BSPCLOCK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BSPCLOCK_SYSCLK_HZ              170000000U
/* 24 MHz / 6 * 85 / 2 = 170 MHz, VCO at 340 MHz */
#define BSPCLOCK_PLLM                   LL_RCC_PLLM_DIV_6
#define BSPCLOCK_PLLN                   85U
#define BSPCLOCK_PLLR                   LL_RCC_PLLR_DIV_2
/* 170 MHz in range 1 boost needs 4 wait states (RM0440 table 9) */
#define BSPCLOCK_FLASH_LATENCY          LL_FLASH_LATENCY_4
/* Busy-loop count that keeps HCLK at SYSCLK/2 for at least 1 us after the switch */
#define BSPCLOCK_AHB_STEP_LOOPS         200U

#define BSPCLOCK_LATENCY_TIMEOUT_MS     5U
#define BSPCLOCK_HSE_TIMEOUT_MS         100U
#define BSPCLOCK_PLL_TIMEOUT_MS         5U
#define BSPCLOCK_SWITCH_TIMEOUT_MS      5U

#define BSPCLOCK_OK                     1
#define BSPCLOCK_ERR_LATENCY            (-1)
#define BSPCLOCK_ERR_HSE                (-2)
#define BSPCLOCK_ERR_PLL                (-3)
#define BSPCLOCK_ERR_SWITCH             (-4)

typedef uint32_t (*pfBspClockIsReady)(void);

int8_t bspClockInit(void);

#ifdef __cplusplus
}
#endif

#endif /* BSPCLOCK_H */
/**************************End of file********************************/
